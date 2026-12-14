#!/usr/bin/env bash
# =============================================================================
# 一条指令启动真机：清残留 -> 起 launch -> **验证真的加载了真机插件**
# =============================================================================
#
#   source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
#   $HW_ARM_SCRIPTS/arm_up.sh              # 真机 + 重力补偿
#   $HW_ARM_SCRIPTS/arm_up.sh --mock       # 假硬件（不接真机时用）
#   $HW_ARM_SCRIPTS/arm_up.sh --rviz       # 额外开 RViz
#
# ═══════════════════════════════════════════════════════════════════════════
# ⚠️ 为什么需要它 —— 2026-12-13 真实踩到的坑
# ═══════════════════════════════════════════════════════════════════════════
# 现象：明明传了 use_fake_hardware:=false，日志里却是
#           Loaded hardware 'hw_arm_hardware_interface' from plugin
#           'mock_components/GenericSystem'
#       电机根本没使能（真机一直没动）。
#
# 根因：**有一个 mock 的 robot_state_publisher 残留着**（34 分钟前起的），
#       它在 /robot_description 上发的是 mock URDF；
#       新起的 ros2_control_node 从**话题**拿到那份 URDF，于是加载了 mock 插件。
#       查法：/tmp/launch_params_*.yaml 里能看到 mock_components/GenericSystem。
#
# 所以本脚本做三件事：
#   ① 起之前**清掉所有 robot_state_publisher / ros2_control_node / spawner**
#   ② 起之后**在日志里核对插件名**，是 mock 就直接报错退出（不让它悄悄跑假硬件）
#   ③ 打印实际的 update_rate（真源头是 controllers yaml，不是 launch 参数）
# =============================================================================
set -o pipefail

WS="$HOME/hw_arm/hw_arm_ws"
SCRIPTS="$WS/src/hw_arm_description/scripts"
ENV_SH="$SCRIPTS/env.sh"
LOGDIR="${TMPDIR:-/tmp}/hw_arm_arm"
USE_MOCK=0
RVIZ=0
EXTRA_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --mock) USE_MOCK=1 ;;
    --rviz) RVIZ=1 ;;
    -h|--help) awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 && !/^#/ {exit}' "$0"; exit 0 ;;
    *) EXTRA_ARGS+=("$1") ;;
  esac
  shift
done

# ── 环境 ──────────────────────────────────────────────────────────────────────
if [ ! -f "$ENV_SH" ]; then
  echo "❌ 找不到 $ENV_SH"
  exit 2
fi
# shellcheck disable=SC1090
source "$ENV_SH"

if [ "$USE_MOCK" -eq 1 ]; then
  FAKE=true
  echo "  模式: **假硬件（mock）** —— 不会让真机动"
else
  FAKE=false
  echo "  模式: **真机**"
fi

# ── ① 清残留 ──────────────────────────────────────────────────────────────────
# ⚠️ 用 -x 精确匹配 comm（进程名截断到 15 字符），
#    绝不用 pkill -f —— 那会打中命令行里含同样字符串的 shell 自己（踩过）。
echo
echo "  ── 清理残留 ──"
kill_by_comm() {
  local comm="$1" n=0 pid
  for pid in $(pgrep -x "$comm" 2>/dev/null); do
    kill -TERM "$pid" 2>/dev/null && n=$((n+1))
  done
  [ "$n" -gt 0 ] && echo "     $comm: 关了 $n 个"
  return 0
}
for c in robot_state_pub ros2_control_no spawner; do
  kill_by_comm "$c"
done
sleep 2
for c in robot_state_pub ros2_control_no; do
  for pid in $(pgrep -x "$c" 2>/dev/null); do
    kill -KILL "$pid" 2>/dev/null && echo "     $c: 强杀 $pid"
  done
done
sleep 1

LEFT=$(pgrep -x robot_state_pub 2>/dev/null; pgrep -x ros2_control_no 2>/dev/null)
if [ -n "${LEFT:-}" ]; then
  echo "  ❌ 还有残留：$LEFT"
  exit 3
fi
echo "     ✅ 干净"

# ── ② 起 launch ──────────────────────────────────────────────────────────────
mkdir -p "$LOGDIR"
LOG="$LOGDIR/arm_$(date +%Y%m%d_%H%M%S).log"

CMD=(ros2 launch hw_arm_bringup hw_arm.launch.py
     "use_fake_hardware:=$FAKE"
     can_interface:=can0
     "rviz:=$([ "$RVIZ" -eq 1 ] && echo true || echo false)"
     controllers:=joint_state_broadcaster,hw_arm_controller
     gravity_compensation:=true
     gravity_dry_run:=false)

echo
echo "  ── 启动 ──"
echo "     ${CMD[*]}"
"${CMD[@]}" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}" 2>&1 | tee "$LOG" &
LPID=$!
# 让 tee 在脚本退出时也结束
trap 'kill -TERM $LPID 2>/dev/null; sleep 1; kill -KILL $LPID 2>/dev/null' EXIT INT TERM

# ── ③ 等日志出现插件名，核对 ─────────────────────────────────────────────────
echo
echo "  ── 核对硬件插件 ──"
PLUGIN=""
for _ in $(seq 1 60); do
  PLUGIN=$(grep -oE "plugin '(mock_components/GenericSystem|hw_arm_hardware/HwArmHW|hw_arm_hardware[^']*)'" "$LOG" 2>/dev/null | head -1)
  [ -n "$PLUGIN" ] && break
  grep -q "电机保持失能" "$LOG" 2>/dev/null && break
  sleep 0.5
done

if [ -z "$PLUGIN" ]; then
  echo "  ⚠️ 60 秒内没看到插件加载日志，看一下 $LOG"
else
  echo "     $PLUGIN"
fi

if [ "$USE_MOCK" -eq 0 ]; then
  if echo "$PLUGIN" | grep -q "mock_components"; then
    echo
    echo "  ❌❌ 明明要真机，却加载了 **mock_components/GenericSystem**！"
    echo "     说明 /robot_description 被别的（mock）发布者占了。"
    echo "     再查一遍：ps -eo pid,etime,comm | grep robot_state_pub"
    echo "     日志：$LOG"
    exit 4
  elif echo "$PLUGIN" | grep -q "hw_arm_hardware"; then
    echo "     ✅ 真机插件已加载"
  fi
  # 插件加载成功 != 硬件初始化成功。2026-12-14 踩过：
  # 插件名打对了、但 on_init 里参数校验失败 -> Failed to initialize hardware
  # -> 电机不使能，而脚本还在报 OK。这里补一道检查。
  if grep -qE "Failed to initialize hardware|failed to initialize" "$LOG" 2>/dev/null; then
    echo
    echo "  XX 硬件初始化失败（插件加载了但 on_init 报错）—— 电机不会使能！"
    grep -E "ERROR.*HwArmHW|Failed to initialize hardware" "$LOG" | head -4 | sed 's/^/       /'
    echo "     日志：$LOG"
    exit 5
  fi
fi

# ── ④ 报告实际 update_rate 和使能情况 ────────────────────────────────────────
sleep 3
echo
echo "  ── 状态 ──"
RATE=$(grep -oE "update rate is [0-9]+ Hz" "$LOG" 2>/dev/null | head -1)
echo "     ${RATE:-（日志里没有 update rate）}"
grep -q "电机保持失能" "$LOG" 2>/dev/null && {
  echo "     ❌ 电机**保持失能**："
  grep -A4 "电机保持失能" "$LOG" | sed 's/^/        /'
}
grep -E "重力补偿: 开|g\(q=0\) 标称URDF" "$LOG" 2>/dev/null | sed 's/^/     /'

# ⭐ 摩擦前馈单独拎出来，用分隔线标出来（用户反馈原来的 [WARN] 行太容易漏看）
FRIC=$(grep -oE "摩擦前馈: \[[^]]*\] N·m  eps=[0-9.]+" "$LOG" 2>/dev/null | head -1)
if [ -n "$FRIC" ]; then
  echo "     ────────────────────────────────────────────────"
  echo "     ⭐⭐⭐  ${FRIC}"
  if echo "$FRIC" | grep -q "\[0.000 0.000 0.000 0.000 0.000 0.000\]"; then
    echo "            ↑ 全 0 = 摩擦前馈**已关闭**"
  else
    echo "            ↑ 非 0 的轴才生效（按 N·m 逐轴）"
  fi
  echo "     ────────────────────────────────────────────────"
else
  echo "     ⭐ 摩擦前馈: （日志里没有这一行 —— 说明参数没传到硬件）"
fi
if grep -q "g(q=0) θ̂模型" "$LOG" 2>/dev/null; then
  echo "     ⚠️ 日志里出现了 θ̂模型 —— 不应该（现在只走 URDF 标称）"
fi

echo
echo "  ⭐ 日志：$LOG"
echo "  ⭐ Ctrl-C 关闭（会同时失能电机）"
echo
wait $LPID
