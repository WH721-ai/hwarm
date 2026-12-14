#!/usr/bin/env python3
"""关节空间阻抗测试 —— 量"推一下松手，它回到哪、多快、多硬"

═══════════════════════════════════════════════════════════════════════════
先说清楚这个脚本**不做什么**
═══════════════════════════════════════════════════════════════════════════
  · **不主动发任何运动命令** —— 阻抗模式下位置环是软的，发位置命令没有意义
  · 只做三件事：读 /joint_states、调 set_impedance 服务、调 impedance.kp/kd 参数
  · 推力来自**你本人用手推**

═══════════════════════════════════════════════════════════════════════════
它量什么
═══════════════════════════════════════════════════════════════════════════
  1. **最大偏移**  你推到的最大角度（每个关节）
  2. **残余偏移**  松手静置后还剩多少（这个应该接近 0；不为 0 说明有恒定外力/摩擦死区）
  3. **恢复时间**  从最大偏移回到残余偏移 1.1 倍以内用了多久
  4. **等效刚度**  τ / Δq（要求 /joint_states 里带 effort）
                   —— 与设定的 impedance.kp 对比，能看出实际柔顺度对不对
  5. **振荡检查**  松手后是否来回摆（欠阻尼的特征）

  ⚠️ 第 4 项最重要：如果实测刚度远小于设定 kp，说明
     · 摩擦/背隙吃掉了位移，或者
     · 重力前馈在替你"推"，你看到的偏移不是 kp 造成的
     这两种情况下，"调 kp" 的效果会和预期不一样。

═══════════════════════════════════════════════════════════════════════════
前置条件（缺一个就别跑）
═══════════════════════════════════════════════════════════════════════════
  · 重力补偿**已生效**：gravity_compensation:=true gravity_dry_run:=false
  · 重力前馈：控制器用 URDF 标称惯性参数算 g(q)（2026-12-13 起不再用 θ̂）
  · 位置控制器 active（阻抗是从位置模式切过去的，kp_scale 要能往下走）
  · **机械臂周围清空，手能自由推**
  · ⚠️ 先跑 gravity_verify 确认松手不掉，再进阻抗

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
  source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

  # 1) 摆到工作位形（避开零位与限位）
  python3 $HW_ARM_SCRIPTS/goto_pose.py --deg 0 30 25 0 0 0 --time 10

  # 2) 用默认增益测一次
  python3 $HW_ARM_DIAGNOSTICS/impedance_test.py

  # 3) 指定增益（会先 ros2 param set 再进阻抗）
  python3 $HW_ARM_DIAGNOSTICS/impedance_test.py \\
      --kp 15 20 15 4 2 2 --kd 1.3 1.4 1.0 0.5 0.3 0.3

  # 4) 只记录不改模式（比如你已经在阻抗模式里了）
  python3 $HW_ARM_DIAGNOSTICS/impedance_test.py --record-only

  # 5) 对比两组增益：分别跑，脚本会把结果存 CSV
  python3 $HW_ARM_DIAGNOSTICS/impedance_test.py --kp 8 10 8 2 1 1 --csv /tmp/imp_soft.csv
  python3 $HW_ARM_DIAGNOSTICS/impedance_test.py --kp 20 25 20 5 3 3 --csv /tmp/imp_hard.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
HW_NODE = "/hw_arm_hardware_interface"
RAD2DEG = 180.0 / math.pi


def _need_rclpy():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_srvs.srv import SetBool
        return rclpy, Node, JointState, SetBool
    except ImportError:
        print("❌ 找不到 rclpy —— 先 source env.sh")
        sys.exit(2)


# 尽力导入；失败也不让模块崩（纯分析部分在 impedance_core.py，可独立单测）
try:
    rclpy, Node, JointState, SetBool = _need_rclpy()
except SystemExit:
    rclpy = Node = JointState = SetBool = None

# 纯分析逻辑在 impedance_core.py（不依赖 ROS）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from impedance_core import analyse, report  # noqa: E402


# ─────────────────────────────────────────────────────────────────────────────
class Monitor(Node):
    def __init__(self):
        super().__init__("impedance_test")
        self.q = None
        self.dq = None
        self.tau = None
        self.t_last = 0.0
        self.samples: list[tuple] = []       # (t, q(6), dq(6), tau(6))
        self.create_subscription(JointState, "/joint_states", self._cb, 100)
        self.cli = self.create_client(SetBool, f"{HW_NODE}/set_impedance")

    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        self.q = np.array([msg.position[idx[j]] for j in JOINTS], dtype=float)
        self.dq = (np.array([msg.velocity[idx[j]] for j in JOINTS], dtype=float)
                   if len(msg.velocity) == len(msg.name) else np.zeros(6))
        self.tau = (np.array([msg.effort[idx[j]] for j in JOINTS], dtype=float)
                    if len(msg.effort) == len(msg.name) else None)
        self.t_last = time.monotonic()
        self.samples.append((time.monotonic(), self.q.copy(), self.dq.copy(),
                             None if self.tau is None else self.tau.copy()))

    def wait_state(self, timeout=20.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.q is not None and (time.monotonic() - self.t_last) < 0.3:
                return True
        return False

    def pump(self, seconds):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.02)

    def set_impedance(self, on: bool, timeout=5.0):
        if not self.cli.wait_for_service(timeout_sec=timeout):
            print(f"❌ 找不到服务 {HW_NODE}/set_impedance")
            print("   → bringup 里用了 hardware 插件吗？控制器是 hardware_interface 吗？")
            return False
        req = SetBool.Request()
        req.data = on
        fut = self.cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            print("❌ set_impedance 调用超时")
            return False
        ok = fut.result().success
        print(f"  set_impedance({on}) -> {'✅ success' if ok else '❌ fail'} "
              f"{fut.result().message}")
        return ok


def set_param(node, name, values):
    """ros2 param set 的等价物（直接调参数服务，避免起子进程）。"""
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
    from rclpy.parameter import Parameter as P
    cli = node.create_client(SetParameters, f"{HW_NODE}/set_parameters")
    if not cli.wait_for_service(timeout_sec=5.0):
        print(f"  ⚠️ 找不到 {HW_NODE}/set_parameters，跳过设 {name}")
        return False
    arr = [float(v) for v in values]
    req = SetParameters.Request()
    req.parameters = [
        Parameter(name=name,
                  value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                       double_array_value=arr))]
    fut = cli.call_async(req)
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if fut.done() and fut.result().results and fut.result().results[0].successful:
        print(f"  ✅ {name} = {arr}")
        return True
    print(f"  ❌ {name} 设置失败"
          + (f"：{fut.result().results[0].reason}" if fut.done() else "（超时）"))
    return False



# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kp", nargs=6, type=float, default=None,
                    help="阻抗 kp（N·m/rad），不给就用当前参数")
    ap.add_argument("--kd", nargs=6, type=float, default=None,
                    help="阻抗 kd（N·m·s/rad）")
    ap.add_argument("--max-dev", type=float, default=None,
                    help="impedance.max_dev（rad），安全限幅")
    ap.add_argument("--ramp", type=float, default=None,
                    help="进阻抗的斜坡时间（秒），默认用当前 gravity_ramp_time，"
                         "整段需要 2× 这个时间")
    ap.add_argument("--push-thresh", type=float, default=3.0,
                    help="判定「被推动」的角度阈值（度），默认 3")
    ap.add_argument("--record-only", action="store_true",
                    help="不切模式、不改参数，只记录并分析（你已经手动进阻抗了）")
    ap.add_argument("--max-seconds", type=float, default=60.0,
                    help="最长记录时间（秒），默认 60")
    ap.add_argument("--csv", default="",
                    help="把采样存成 CSV（便于对比两组增益）")
    ap.add_argument("--yes", action="store_true", help="跳过确认")
    args = ap.parse_args()

    print("═" * 70)
    print(" 关节空间阻抗测试")
    print("═" * 70)
    print(" ⚠️ 前置：重力补偿已生效、机械臂周围清空、你手能自由推")
    print(" ⚠️ 这个脚本**不会主动动机械臂**，推力全部来自你的手")

    if not args.yes:
        print("\n 确认后继续：")
        try:
            if input("   输入 yes 回车：").strip().lower() != "yes":
                print("  已取消")
                return 0
        except (EOFError, KeyboardInterrupt):
            print("\n  已取消")
            return 0

    if rclpy is None:
        print("❌ 找不到 rclpy —— 先 source env.sh")
        return 2
    rclpy.init()
    node = Monitor()
    try:
        if not node.wait_state():
            print("❌ 收不到 /joint_states —— bringup 起了吗？")
            return 2
        q0 = node.q.copy()
        print(f"\n基线位形 [deg] {fmt_q(q0)}")
        if node.tau is None:
            print("  ⚠️ /joint_states 没有 effort —— 等效刚度算不出来（其余照常）")

        if not args.record_only:
            # 先调增益
            if args.kp:
                set_param(node, "impedance.kp", args.kp)
            if args.kd:
                set_param(node, "impedance.kd", args.kd)
            if args.max_dev:
                from rcl_interfaces.srv import SetParameters
                from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
                cli = node.create_client(SetParameters, f"{HW_NODE}/set_parameters")
                if cli.wait_for_service(timeout_sec=5.0):
                    req = SetParameters.Request()
                    req.parameters = [Parameter(
                        name="impedance.max_dev",
                        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                             double_value=float(args.max_dev)))]
                    cli.call_async(req)
                    print(f"  ✅ impedance.max_dev = {args.max_dev}")

            # 读当前 kp 用于对比
            kp_now = args.kp if args.kp else [float("nan")] * 6

            ramp = args.ramp if args.ramp is not None else 5.0
            print(f"\n进入阻抗模式（斜坡 {ramp:.1f}s × 2 段 = 约 {2*ramp:.0f}s）...")
            node.samples.clear()
            if not node.set_impedance(True):
                return 2
            node.pump(2 * ramp + 1.0)
            print("  ✅ 应该在阻抗模式了（位置环已软）")
            q0 = node.q.copy()
            print(f"  进入后的基线 [deg] {fmt_q(q0)}")
        else:
            kp_now = args.kp if args.kp else [float("nan")] * 6
            print("\n（--record-only：不改模式，直接用当前状态记录）")

        # ── 记录推-松手 ──
        print("\n" + "─" * 70)
        print(" 现在**用手推机械臂**，推到明显偏移，然后**松手不动**")
        print(" 脚本会自动检测「推上去 → 松手 → 稳定」，最多等 "
              f"{args.max_seconds:.0f} s")
        print("─" * 70)

        node.samples.clear()
        thresh = math.radians(args.push_thresh)
        t0 = time.monotonic()
        pushed = False
        t_release = None
        while time.monotonic() - t0 < args.max_seconds:
            node.pump(0.05)
            dev = np.abs(node.q - q0)
            if not pushed:
                if dev.max() > thresh:
                    pushed = True
                    print(f"  ✅ 检测到推动（最大偏移 {dev.max()*RAD2DEG:.1f}°）")
            else:
                if dev.max() < math.radians(1.0):
                    if t_release is None:
                        t_release = time.monotonic()
                        print("  ✅ 检测到松手回落，再等 4 s 收尾...")
                    elif time.monotonic() - t_release > 4.0:
                        break
                else:
                    t_release = None
            # 进度
            el = time.monotonic() - t0
            if int(el * 2) != int((el - 0.05) * 2):
                print(f"    t={el:5.1f}s  最大偏移 {dev.max()*RAD2DEG:5.1f}°")

        if not pushed:
            print(f"\n  ⚠️ {args.max_seconds:.0f}s 内没检测到 >{args.push_thresh}° 的推动")
            print("     · 阻抗没生效？看 bringup 日志里 kp_scale 有没有降到 0")
            print("     · 或推力太小 —— 用 --push-thresh 调低阈值")
            return 1

        node.pump(1.0)                       # 多收 1 s 尾巴
        r = analyse(node.samples, q0, kp_now)
        report(r)

        if args.csv:
            with open(args.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t"] + [f"q{i+1}" for i in range(6)]
                           + [f"dq{i+1}" for i in range(6)]
                           + [f"tau{i+1}" for i in range(6)])
                for t, q, dq, tau in node.samples:
                    w.writerow([f"{t - node.samples[0][0]:.4f}"]
                               + [f"{v:.6f}" for v in q]
                               + [f"{v:.6f}" for v in dq]
                               + [f"{v:.6f}" for v in (tau if tau is not None
                                                       else [float('nan')] * 6)])
            print(f"\n  采样已存 {args.csv}")

        if not args.record_only:
            print("\n退出阻抗模式...")
            node.set_impedance(False)
            node.pump(2.0)

    except KeyboardInterrupt:
        print("\n\n⚠️ 被中断 —— **如果你还在阻抗模式里，请手动退出：**")
        print(f"   ros2 service call {HW_NODE}/set_impedance "
              "std_srvs/srv/SetBool \"{data: false}\"")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
