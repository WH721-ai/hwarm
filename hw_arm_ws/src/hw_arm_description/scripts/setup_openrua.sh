#!/usr/bin/env bash
# =============================================================================
# 拉取/重建 OpenRUA 上游源码（纯净 clone，钉住版本）
# =============================================================================
#
#   source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
#   $HW_ARM_SCRIPTS/setup_openrua.sh
#
# 做什么：
#   把 terminalworld/OpenRUA 按 OPENRUA_COMMIT 里钉定的 tag/commit
#   克隆到 ~/hw_arm/openRUA/。
#
# ⚠️ 为什么单独一个脚本：
#   openRUA/ 是**第三方源码**，不入本仓库（见 .gitignore）。
#   只把版本号钉在 OPENRUA_COMMIT 里，出问题能确定上游版本、也能复现。
#
# ⚠️ **绝对不要**在 openRUA/ 里改任何东西。
#    我们对 OpenRUA 的所有改动都在 openrua_hw_arm/ 下，
#    这样 `cd openRUA && git status` 永远是干净的，方便追溯。
#
# 选项：
#   --check     只检查现状，不克隆
#   --force     目录已存在也重建（会删掉旧 clone）
#   -h|--help
# =============================================================================
set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HW_ARM="$(cd "$HERE/../../../.." && pwd)"
TARGET="$HW_ARM/openRUA"
PIN_FILE="$HW_ARM/OPENRUA_COMMIT"

CHECK_ONLY=0
FORCE=0

while [ $# -gt 0 ]; do
  case "$1" in
    --check) CHECK_ONLY=1 ;;
    --force) FORCE=1 ;;
    -h|--help) awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 && !/^#/ {exit}' "$0"; exit 0 ;;
    *) echo "未知参数：$1（用 -h 看帮助）"; exit 2 ;;
  esac
  shift
done

echo "  hw_arm = $HW_ARM"
echo "  target = $TARGET"

# ── 从 OPENRUA_COMMIT 读钉定的版本 ────────────────────────────────────────────
if [ ! -f "$PIN_FILE" ]; then
  echo "❌ 找不到 $PIN_FILE（版本钉定文件）"
  exit 2
fi
URL=$(awk -F': *' '/^upstream:/ {print $2; exit}' "$PIN_FILE")
TAG=$(awk -F': *' '/^tag:/ {print $2; exit}' "$PIN_FILE")
COMMIT=$(awk -F': *' '/^commit:/ {print $2; exit}' "$PIN_FILE")
if [ -z "${URL:-}" ] || [ -z "${TAG:-}" ]; then
  echo "❌ $PIN_FILE 里缺 upstream 或 tag"
  exit 2
fi
echo "  pinned = $TAG  ($COMMIT)"
echo

# ── 现状检查 ──────────────────────────────────────────────────────────────────
describe_current() {
  if [ ! -d "$TARGET/.git" ]; then
    echo "  当前：未安装"
    return 1
  fi
  local cur_tag cur_commit dirty
  cur_tag=$(git -C "$TARGET" describe --tags 2>/dev/null || echo "(no tag)")
  cur_commit=$(git -C "$TARGET" rev-parse HEAD 2>/dev/null || echo "?")
  dirty=$(git -C "$TARGET" status --porcelain 2>/dev/null | wc -l)
  echo "  当前：$cur_tag  $cur_commit"
  if [ "$dirty" -ne 0 ]; then
    echo "  ⚠️⚠️ 有 $dirty 个未提交改动 —— 上游源码**不纯净**了！"
    echo "     这些改动应该挪到 openrua_hw_arm/ 里。列出前几个："
    git -C "$TARGET" status --porcelain | head -5 | sed 's/^/        /'
    return 2
  fi
  echo "  纯净：✅ git status 干净"
  [ "$cur_commit" = "$COMMIT" ] && echo "  和钉定的 commit 一致 ✅" || echo "  ⚠️ 和钉定的 commit 不一致（钉定的是 ${COMMIT:0:12}）"
  return 0
}

if describe_current; then
  [ "$CHECK_ONLY" -eq 1 ] && exit 0
  if [ "$FORCE" -eq 0 ]; then
    echo
    echo "  ✅ 已经装好了，不用重装（要强制重建加 --force）"
    exit 0
  fi
fi
[ "$CHECK_ONLY" -eq 1 ] && exit 1

# ── 重建 ──────────────────────────────────────────────────────────────────────
if [ -d "$TARGET" ]; then
  echo
  echo "  --force：删掉旧的 $TARGET"
  # 安全检查：确认要删的确实是 OpenRUA clone，不是别的目录
  if [ -d "$TARGET/.git" ]; then
    remote=$(git -C "$TARGET" remote get-url origin 2>/dev/null || echo "")
    case "$remote" in
      *terminalworld/OpenRUA*) echo "  确认是 OpenRUA clone（origin=$remote），删" ;;
      *) echo "  ❌ origin 不是 terminalworld/OpenRUA（$remote），拒绝删除"; exit 3 ;;
    esac
  else
    echo "  ⚠️ 不是 git 仓库，但路径和 --force 都符合，仍然删除"
  fi
  rm -rf "$TARGET"
fi

echo
echo "  克隆 $URL @ $TAG …"
if ! git clone --depth 1 --branch "$TAG" "$URL" "$TARGET"; then
  echo "❌ clone 失败（检查网络，或 tag 名写错）"
  exit 3
fi

echo
echo "  核对 ────────────────────────────────"
describe_current
echo
echo "  ✅ 完成。下一步："
echo "     python3 -m pip install --user -e $TARGET    # 若要装成包（可选）"
echo "     或直接读源码： $TARGET/README.md"
