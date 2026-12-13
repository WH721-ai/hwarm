#!/usr/bin/env bash
# =============================================================================
# 一条命令启动/关闭全部相机：全局 D435 + 腕部 2D + 网页视图
# =============================================================================
#
#   source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
#   $HW_ARM_SCRIPTS/cameras_up.sh
#
# 起来之后浏览器打开：  http://127.0.0.1:8080/
#
# Ctrl-C（或 kill 本脚本、或另开终端跑 --stop）会把三个进程
# **连同 ros2 launch 派生的子进程**一起关掉。
#
# -----------------------------------------------------------------------------
# 选项
# -----------------------------------------------------------------------------
#   --no-d435     不启动全局 D435
#   --no-wrist    不启动腕部 2D
#   --no-web      不启动网页服务
#   --port N      网页端口（默认 8080）
#   --size WxH    腕部分辨率（默认 1280x720）
#   --fps N       腕部发布频率（默认 15）
#   --no-kill     如果已有相机进程在跑，不自动杀，直接退出
#   --stop        只关闭正在跑的相机，不启动
#   -h|--help
#
# ⚠️ 为什么需要它：
#   UVC 相机同一时刻只能被**一个进程**打开，所以相机节点必须唯一。
#   本脚本负责"正确地起这三件事，并正确地把它们连同子进程一起关掉"。
#
# ⚠️ 踩过的坑（写在代码里免得再犯）：
#   ① `setsid cmd &` 再用 `$!` 当进程组 ID 不行 —— setsid 会 fork，
#      $! 是 setsid 自己，不是新的组长。改成"PID 直杀 + 特征串兜底"。
#   ② ROS 的 setup.bash 不是 `set -u` 安全的，会遇到未定义变量
#      （AMENT_TRACE_SETUP_FILES）。所以全程不启用 -u。
#   ③ 本脚本的 cmdline 是 `bash ./cameras_up.sh`，**不含**那些特征串，
#      所以 pkill -f 不会误杀自己。但如果用 `pkill -f cameras_up` 从外部清，
#      会连自己的 shell 一起打中 —— 别那么用。
# =============================================================================

set -o pipefail

WS="$HOME/hw_arm/hw_arm_ws"
SCRIPTS="$WS/src/hw_arm_description/scripts"
ENV_SH="$SCRIPTS/env.sh"
PORT=8080
SIZE="1280x720"
FPS=15
START_D435=1
START_WRIST=1
START_WEB=1
AUTO_KILL=1
STOP_ONLY=0

while [ $# -gt 0 ]; do
  case "$1" in
    --no-d435)  START_D435=0 ;;
    --no-wrist) START_WRIST=0 ;;
    --no-web)   START_WEB=0 ;;
    --port)     PORT="$2"; shift ;;
    --size)     SIZE="$2"; shift ;;
    --fps)      FPS="$2"; shift ;;
    --no-kill)  AUTO_KILL=0 ;;
    --stop)     STOP_ONLY=1 ;;
    -h|--help)  awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 && !/^#/ {exit}' "$0"; exit 0 ;;
    *) echo "未知参数：$1（用 -h 看帮助）"; exit 2 ;;
  esac
  shift
done

# =============================================================================
# 进程管理（**必须先定义，后面任何地方都可能用到**）
# =============================================================================
LOGDIR="${TMPDIR:-/tmp}/hw_arm_cameras"
mkdir -p "$LOGDIR"
PGIDS=()
PGID_FILE="$LOGDIR/pgids.txt"

# ⚠️⚠️ 这里刻意**不用 pkill -f**。
#     实测踩坑：pkill -f "usb_cam_node\.py" 会把**任何 cmdline 里含这个串的进程**
#     都杀掉 —— 包括正在执行 `ps | grep usb_cam_node.py` 的那个 shell 自己。
#     正确做法是让每个子进程进**自己的进程组**（setsid），退出时按 PGID 整组关。
#
#     setsid 在"当前进程不是进程组组长"时会直接 setsid()+exec，**不会 fork**，
#     所以 $! 拿到的新进程 PID 就是它的 PGID。

cleanup() {
  local quiet="${1:-0}"
  [ "$quiet" -eq 0 ] && echo "  正在关闭相机进程…"

  local pg all=("${PGIDS[@]:-}" "${TGIDS[@]:-}")
  for pg in "${all[@]:-}"; do
    [ -z "${pg:-}" ] && continue
    kill -TERM -"$pg" 2>/dev/null || kill -TERM "$pg" 2>/dev/null
  done
  sleep 2

  for pg in "${all[@]:-}"; do
    [ -z "${pg:-}" ] && continue
    kill -KILL -"$pg" 2>/dev/null || kill -KILL "$pg" 2>/dev/null
  done
  sleep 1

  rm -f "$PGID_FILE"
  [ "$quiet" -eq 0 ] && echo "  ✅ 已关闭"
  return 0
}

# ⚠️ trap 必须在任何"可能中途退出"的逻辑之前装好
trap 'cleanup 0' INT TERM EXIT

start_bg() {   # start_bg <名字> <命令...>
  local name="$1"; shift
  setsid "$@" > "$LOGDIR/$name.log" 2>&1 &
  local pid=$!
  PGIDS+=("$pid")
  echo "$pid $name" >> "$PGID_FILE"
  echo "  ▶ $name  pid=$pid(pgid)  log=$LOGDIR/$name.log"
}

# ── --stop：只关闭 ────────────────────────────────────────────────────────────
if [ "$STOP_ONLY" -eq 1 ]; then
  trap - EXIT          # 避免退出时再清一遍
  # ⚠️ 新进程里 PGIDS 是空的，只能靠上次启动时写下的 pgid 文件。
  #    这也是为什么**不能**用 pkill -f 做这件事：会误杀调用方的 shell。
  if [ -f "$PGID_FILE" ]; then
    while read -r pg name; do
      [ -z "${pg:-}" ] && continue
      TGIDS+=("$pg")
      echo "  发现 $name (pgid=$pg)"
    done < "$PGID_FILE"
  else
    echo "  没有记录到正在跑的相机（$PGID_FILE 不存在）"
    exit 0
  fi
  cleanup 0
  exit 0
fi

TGIDS=()

# =============================================================================
# 环境
# =============================================================================
if [ ! -f "$ENV_SH" ]; then
  echo "❌ 找不到 $ENV_SH"
  exit 2
fi
# shellcheck disable=SC1090
source "$ENV_SH"
echo "  env: HW_ARM_SCRIPTS=$HW_ARM_SCRIPTS"
echo "  ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-<未设>}"

# =============================================================================
# 前置：清掉旧的相机进程
# =============================================================================
OLD=$(pgrep -f "realsense2_camera_node|usb_cam_node\.py|cam_web_view\.py" 2>/dev/null | tr '\n' ' ')
if [ -n "${OLD// /}" ]; then
  echo "  ⚠️ 发现已有相机进程：$OLD"
  if [ "$AUTO_KILL" -eq 1 ]; then
    echo "     正在关闭（--no-kill 可以改成直接退出）"
    cleanup 1
  else
    echo "  ❌ 已有进程在跑，按 --no-kill 的要求退出"
    exit 3
  fi
fi

# =============================================================================
# 启动
# =============================================================================
echo
echo "  启动相机 ----------"

if [ "$START_D435" -eq 1 ]; then
  start_bg d435 ros2 launch realsense2_camera rs_launch.py \
    enable_color:=true enable_depth:=true align_depth.enable:=true \
    enable_infra:=false enable_infra1:=false enable_infra2:=false \
    depth_module.depth_profile:=640x480x30 \
    rgb_camera.color_profile:=640x480x30
fi

if [ "$START_WRIST" -eq 1 ]; then
  start_bg wrist python3 "$SCRIPTS/usb_cam_node.py" --size "$SIZE" --fps "$FPS"
fi

if [ "$START_WEB" -eq 0 ]; then
  echo "  （跳过网页服务）"
else
  sleep 6    # 给相机节点一点时间先把话题建起来
  start_bg web python3 "$SCRIPTS/cam_web_view.py" --port "$PORT"
fi

# =============================================================================
# 等待话题
# =============================================================================
echo
echo "  等待话题 ----------"
want=0
[ "$START_D435"  -eq 1 ] && want=$((want+1))
[ "$START_WRIST" -eq 1 ] && want=$((want+1))
ok=0
for _ in $(seq 1 20); do
  topics=$(ros2 topic list 2>/dev/null || true)
  ok=0
  if [ "$START_D435" -eq 1 ] && echo "$topics" | grep -q "/camera/camera/color/image_raw"; then ok=$((ok+1)); fi
  if [ "$START_WRIST" -eq 1 ] && echo "$topics" | grep -q "/wrist/image_raw"; then ok=$((ok+1)); fi
  if [ "$want" -eq 0 ] || [ "$ok" -ge "$want" ]; then
    echo "  ✅ 话题就绪（$ok/$want）"
    break
  fi
  sleep 0.5
done
[ "$ok" -lt "$want" ] && echo "  ⚠️ 等话题超时（$ok/$want），日志在 $LOGDIR"

echo
if [ "$START_WEB" -eq 1 ]; then
  echo "  ⭐ 浏览器打开：  http://127.0.0.1:$PORT/"
  echo "     网页索引列出：global / global_depth / wrist"
  echo "     AI 取单帧：   curl -s http://127.0.0.1:$PORT/global/snapshot.jpg -o /tmp/g.jpg"
fi
echo "  ⭐ 话题检查：   ros2 topic hz /camera/camera/color/image_raw"
echo "  ⭐ 关闭方式：   Ctrl-C  或  另开终端 $0 --stop"
echo
echo "  ---------- 运行中 ----------"
echo

# =============================================================================
# 守护：任一进程退出就收尾
# =============================================================================
while :; do
  alive=0
  for pid in "${PGIDS[@]:-}"; do
    [ -z "${pid:-}" ] && continue
    # 组长的 /proc 还在说明组还活着（组长退出后子进程仍可能存活，
    # 所以用 kill -0 -PGID 判断整组）
    kill -0 -"$pid" 2>/dev/null && alive=1
  done
  [ "$alive" -eq 0 ] && break
  sleep 1
done

echo "  ⚠️ 有进程退出了，最近的日志："
for f in "$LOGDIR"/*.log; do
  [ -f "$f" ] || continue
  echo "  ── $(basename "$f") ──"
  tail -n 5 "$f" | sed 's/^/     /'
done
