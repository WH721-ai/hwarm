#!/usr/bin/env python3
"""终端里实时看六个关节的角度（就地刷新，不刷屏）

═══════════════════════════════════════════════════════════════════════════
为什么需要它
═══════════════════════════════════════════════════════════════════════════
排查"机械臂不跟随"时，最需要的是三件事同时可见：
  ① **每一帧有没有到**（帧延迟 / 刷新率）—— 判断 joint_states 是否冻住
  ② 关节角有没有**在变**（相对基线的偏移）
  ③ 速度、力矩、离限位多远

`ros2 topic echo` 刷屏看不清，RViz 又不显示数字。
这个脚本就地刷新一个表，一眼能看出"到底动没动"。

═══════════════════════════════════════════════════════════════════════════
显示什么
═══════════════════════════════════════════════════════════════════════════
  · 角度（度和弧度都给）
  · 速度（°/s）
  · 力矩（N·m，来自 effort 状态接口）
  · 距下限 / 距上限（°，少于 5° 会标黄，少于 1° 标红）
  · **帧延迟**：上一帧距今多久。>200 ms 标黄，>500 ms 标红
  · **刷新率**：滑动窗口算出来的实际 Hz
  · 相对**基线**的偏移（启动时的位形，按 b 可重设）

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
  source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

  # 默认：就地刷新，10 Hz
  python3 $HW_ARM_SCRIPTS/watch_joints.py

  # 30 Hz（更接近控制器周期，能看清抖动）
  python3 $HW_ARM_SCRIPTS/watch_joints.py --rate 30

  # 不刷新屏幕，一行一行打（适合重定向到文件）
  python3 $HW_ARM_SCRIPTS/watch_joints.py --line

  # 顺便存 CSV（Ctrl-C 退出）
  python3 $HW_ARM_SCRIPTS/watch_joints.py --csv /tmp/joints.csv

  # 只打一帧就退出（脚本里用）
  python3 $HW_ARM_SCRIPTS/watch_joints.py --once

按键（就地刷新模式下）：
  b  重设基线为当前位置
  q  退出

  ⚠️ 按键功能在部分终端（重定向、非 TTY）下会自动禁用，不影响显示。
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time
from collections import deque

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
RAD2DEG = 180.0 / math.pi

# ANSI
CLR = {"reset": "\033[0m", "dim": "\033[2m", "bold": "\033[1m",
       "red": "\033[31m", "green": "\033[32m", "yellow": "\033[33m",
       "cyan": "\033[36m"}
HOME = "\033[H"
CLEAR_BELOW = "\033[J"
HIDE_CURSOR = "\033[?25l"
SHOW_CURSOR = "\033[?25h"

DEFAULT_LIMITS_DEG = [
    (-180.0, 180.0), (-2.10, 179.81), (-1.40, 175.97),
    (-194.07, 32.15), (-70.97, 70.16), (-360.0, 360.0),
]


def _need_rclpy():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        return rclpy, Node, JointState
    except ImportError:
        print("❌ 找不到 rclpy —— 先 source env.sh")
        sys.exit(2)


# ─────────────────────────────────────────────────────────────────────────────
def load_limits(urdf=""):
    """从 URDF 读关节限位（度）。读不到就用内置默认值。"""
    urdf = urdf or os.environ.get("HW_ARM_URDF", "")
    if not urdf or not os.path.isfile(urdf):
        return list(DEFAULT_LIMITS_DEG)
    try:
        import pinocchio as pin
        m = pin.buildModelFromUrdf(urdf)
        if m.nq < 6:
            return list(DEFAULT_LIMITS_DEG)
        return [(math.degrees(m.lowerPositionLimit[i]),
                 math.degrees(m.upperPositionLimit[i])) for i in range(6)]
    except Exception:                                   # noqa: BLE001
        return list(DEFAULT_LIMITS_DEG)


def color(s, name, enabled):
    return f"{CLR[name]}{s}{CLR['reset']}" if enabled else s


def limit_txt(deg, lo, hi, use_color):
    """离两端还有多远，按危险程度上色。"""
    d_lo, d_hi = deg - lo, hi - deg
    near = min(d_lo, d_hi)
    txt = f"{d_lo:7.1f}° {d_hi:7.1f}°"
    if not use_color:
        return txt
    if near < 1.0:
        return color(txt, "red", True)
    if near < 5.0:
        return color(txt, "yellow", True)
    return txt


# ─────────────────────────────────────────────────────────────────────────────
class Watcher:
    def __init__(self, Node, JointState):
        self.node = Node("watch_joints")
        self.q = None
        self.dq = None
        self.tau = None
        self.t_last = None
        self.n = 0
        self.stamps = deque(maxlen=120)
        self.node.create_subscription(JointState, "/joint_states",
                                      self._cb, 100)

    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        self.q = np.array([msg.position[idx[j]] for j in JOINTS], dtype=float)
        self.dq = (np.array([msg.velocity[idx[j]] for j in JOINTS], dtype=float)
                   if len(msg.velocity) == len(msg.name) else None)
        self.tau = (np.array([msg.effort[idx[j]] for j in JOINTS], dtype=float)
                    if len(msg.effort) == len(msg.name) else None)
        self.t_last = time.monotonic()
        self.n += 1
        self.stamps.append(self.t_last)

    def age(self):
        return None if self.t_last is None else time.monotonic() - self.t_last

    def hz(self):
        if len(self.stamps) < 2:
            return 0.0
        span = self.stamps[-1] - self.stamps[0]
        return (len(self.stamps) - 1) / span if span > 1e-9 else 0.0


# ─────────────────────────────────────────────────────────────────────────────
def render(w, limits, baseline, use_color, line_mode):
    """把当前状态渲染成若干行。"""
    now = time.strftime("%H:%M:%S")
    age = w.age()
    hz = w.hz()

    if age is None:
        age_txt = color("从未收到帧", "red", use_color)
    else:
        ms = age * 1000.0
        s = f"{ms:6.0f} ms"
        if ms > 500:
            s = color(s, "red", use_color)
        elif ms > 200:
            s = color(s, "yellow", use_color)
        age_txt = s

    out = []
    bar = "═" * 88
    out.append(bar)
    out.append(f" hw_arm 关节状态        {now}      "
               f"刷新率 {hz:5.1f} Hz   帧延迟 {age_txt}   第 {w.n} 帧")
    out.append(bar)
    out.append(f"  {'joint':<8}{'deg':>11}{'rad':>11}"
               f"{'deg/s':>11}{'N.m':>11}{'to_low':>9}{'to_high':>9}")

    if w.q is None:
        out.append(f"  {color('还没有 /joint_states —— bringup 起了吗？', 'red', use_color)}")
        out.append(bar)
        return out

    for i, name in enumerate(JOINTS):
        deg = w.q[i] * RAD2DEG
        lo, hi = limits[i]
        dq = (w.dq[i] * RAD2DEG) if w.dq is not None else float("nan")
        tau = w.tau[i] if w.tau is not None else float("nan")
        out.append(f"  {name:<8}{deg:>11.3f}{w.q[i]:>11.5f}"
                   f"{dq:>11.2f}{tau:>11.3f}"
                   f"  {limit_txt(deg, lo, hi, use_color)}")

    if baseline is not None:
        dev = (w.q - baseline) * RAD2DEG
        out.append(bar)
        base_txt = "  ".join(f"{v:+8.2f}" for v in baseline * RAD2DEG)
        dev_txt = "  ".join(f"{v:+8.2f}" for v in dev)
        out.append(f"  基线[deg] {base_txt}")
        out.append(f"  偏移[deg] {dev_txt}"
                   f"    最大 |{np.max(np.abs(dev)):.2f}|°")
    out.append(bar)
    return out


def print_frame(w, limits, baseline, use_color, line_mode, first):
    lines = render(w, limits, baseline, use_color, line_mode)
    if line_mode:
        for ln in lines:
            print(ln)
        sys.stdout.flush()
        return
    if first:
        sys.stdout.write(HIDE_CURSOR)
    sys.stdout.write(HOME + "\n".join(lines) + CLEAR_BELOW)
    sys.stdout.flush()


# ─────────────────────────────────────────────────────────────────────────────
def _keys_enabled():
    try:
        return sys.stdin.isatty() and sys.stdout.isatty()
    except Exception:                                   # noqa: BLE001
        return False


def _read_key():
    """非阻塞读一个键；没有就返回 None。"""
    import select
    try:
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if not r:
            return None
        return sys.stdin.read(1)
    except Exception:                                   # noqa: BLE001
        return None


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rate", type=float, default=10.0,
                    help="刷新率 Hz（默认 10；帧率本身由驱动决定）")
    ap.add_argument("--line", action="store_true",
                    help="逐行打印，不就地刷新（适合重定向）")
    ap.add_argument("--once", action="store_true", help="只打一帧就退出")
    ap.add_argument("--csv", default="", help="把每帧存成 CSV")
    ap.add_argument("--no-color", action="store_true", help="不要 ANSI 颜色")
    ap.add_argument("--urdf", default="", help="URDF 路径（默认 $HW_ARM_URDF）")
    ap.add_argument("--timeout", type=float, default=10.0,
                    help="等第一帧的秒数，默认 10")
    args = ap.parse_args()

    rclpy, Node, JointState = _need_rclpy()
    limits = load_limits(args.urdf)
    use_color = (not args.no_color) and sys.stdout.isatty()
    if args.line:
        use_color = False

    rclpy.init()
    w = Watcher(Node, JointState)
    exit_code = 0
    csv_f = None
    csv_w = None
    baseline = None
    try:
        # 等第一帧
        t0 = time.monotonic()
        while w.q is None and time.monotonic() - t0 < args.timeout:
            rclpy.spin_once(w.node, timeout_sec=0.05)
        if w.q is None:
            print(f"❌ {args.timeout:.0f}s 内没收到 /joint_states")
            print("   查：bringup 起了吗？joint_state_broadcaster 是 active 吗？")
            print("       ros2 control list_controllers")
            return 2

        baseline = w.q.copy()
        keys_ok = _keys_enabled() and not args.line and not args.once

        if args.csv:
            csv_f = open(args.csv, "w", newline="")
            csv_w = csv.writer(csv_f)
            csv_w.writerow(["t"] + [f"q_{j}_rad" for j in JOINTS]
                           + [f"dq_{j}" for j in JOINTS]
                           + [f"tau_{j}" for j in JOINTS])

        if args.once:
            for ln in render(w, limits, baseline, use_color, False):
                print(ln)
            return 0

        period = 1.0 / max(args.rate, 1.0)
        first = True
        if keys_ok:
            import termios
            import tty
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        else:
            fd = old = None

        try:
            while rclpy.ok():
                ts = time.monotonic()
                rclpy.spin_once(w.node, timeout_sec=0.005)
                print_frame(w, limits, baseline, use_color, args.line, first)
                first = False

                if csv_w is not None:
                    csv_w.writerow(
                        [f"{ts:.4f}"]
                        + [f"{v:.6f}" for v in w.q]
                        + [f"{v:.6f}" for v in (w.dq if w.dq is not None
                                                else [float('nan')] * 6)]
                        + [f"{v:.6f}" for v in (w.tau if w.tau is not None
                                                else [float('nan')] * 6)])

                if keys_ok:
                    k = _read_key()
                    if k in ("q", "Q", "\x03"):
                        break
                    if k in ("b", "B"):
                        baseline = w.q.copy()

                rem = period - (time.monotonic() - ts)
                if rem > 0:
                    time.sleep(rem)
        finally:
            if keys_ok and fd is not None:
                import termios
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
    except KeyboardInterrupt:
        pass
    finally:
        if not args.line:
            sys.stdout.write(SHOW_CURSOR + "\n")
            sys.stdout.flush()
        if csv_f is not None:
            csv_f.close()
            print(f"  采样已存 {args.csv}")
        w.node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:                               # noqa: BLE001
            pass
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
