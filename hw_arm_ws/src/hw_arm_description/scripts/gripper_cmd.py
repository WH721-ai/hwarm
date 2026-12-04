#!/usr/bin/env python3
"""夹爪开合命令（只发一条位置命令，不做力控）

行程来自 calibrate_gripper.py 的实测标定：
    0 rad        = 全闭
    1.47078 rad  = 全开（≈84.3°）

用法
────
    # 全开
    ros2 run hw_arm_description gripper_cmd.py --open

    # 全闭
    ros2 run hw_arm_description gripper_cmd.py --close

    # 开到 60%
    ros2 run hw_arm_description gripper_cmd.py --percent 60

    # 直接给电机角度（弧度）
    ros2 run hw_arm_description gripper_cmd.py --rad 0.8

    # 打开后立刻退出（默认会等 1 秒再退，让命令确实发出去）
    ros2 run hw_arm_description gripper_cmd.py --open --hold 0.2

⚠️ 前提
   · 启动命令要带 gripper_enabled:=true
   · 控制器要是 active：
       ros2 control switch_controllers --activate hw_arm_gripper_controller
   · 每次发布要连发若干帧 —— ForwardCommandController 是"收到一次就保持"，
     但如果控制器刚激活、还没收到过命令，它会保持硬件层初始化的位置（=上电位置）。

⚠️ 安全
   本脚本只做**位置**命令，没有力控。夹到东西会一直顶到力矩上限
   （gripper_tau_limit，默认 3 N·m）或堵转。抓易碎物请用小幅值分步靠近。
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node

# 标定值（与 src/hw_arm_description/config/gripper_calibration.yaml 一致）
Q_CLOSED = 0.0
Q_OPEN = 1.47078
ACTION = "/hw_arm_gripper_controller/gripper_cmd"


class GripperCmd(Node):
    def __init__(self) -> None:
        super().__init__("hw_arm_gripper_cmd")
        self.cli = ActionClient(self, GripperCommand, ACTION)
        self.result = None

    def _feedback(self, msg) -> None:
        fb = msg.feedback
        self.get_logger().debug(
            f"feedback pos={fb.position:+.4f} eff={fb.effort:+.2f} "
            f"stalled={fb.stalled} reached={fb.reached_goal}")

    def send(self, q: float, effort: float, timeout: float = 10.0) -> bool:
        if not self.cli.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f"5 秒内没有 action 服务 {ACTION} —— 控制器没起或没激活？\n"
                "  查：ros2 control list_controllers | grep gripper\n"
                "  启：ros2 control switch_controllers --activate "
                "hw_arm_gripper_controller")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = float(q)
        goal.command.max_effort = float(effort)

        fut = self.cli.send_goal_async(goal, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("目标被拒绝")
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=timeout)
        res = res_fut.result()
        if res is None:
            self.get_logger().error(f"{timeout:.0f}s 内没有结果")
            return False

        r = res.result
        # ⚠️ 曾经写错过：这里直接打印 q - Q_CLOSED 当百分比，
        #    于是"全开"显示成 +1.5%。分母忘了。
        pct = (q - Q_CLOSED) / (Q_OPEN - Q_CLOSED) * 100.0
        self.get_logger().info(
            f"gripper_joint -> {q:+.4f} rad（{pct:.0f}% 行程）\n"
            f"  到位={r.reached_goal}  堵转={r.stalled}  "
            f"实测位置={r.position:+.4f}  力矩={r.effort:+.2f} N·m")
        if r.stalled and not r.reached_goal:
            self.get_logger().warn(
                "堵转但没到位 —— 大概率夹到东西了（这是正常的抓取姿态）")
        return bool(r.reached_goal or r.stalled)


def main() -> int:
    ap = argparse.ArgumentParser(description="夹爪开合（位置命令，无力控）")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--open", action="store_true", help="全开")
    g.add_argument("--close", action="store_true", help="全闭")
    g.add_argument("--percent", type=float, help="0=全闭 100=全开")
    g.add_argument("--rad", type=float, help="直接给电机角度（rad）")

    ap.add_argument("--effort", type=float, default=3.0,
                    help="最大夹持力矩 N·m，默认 3.0")
    args = ap.parse_args()

    if args.open:
        q = Q_OPEN
    elif args.close:
        q = Q_CLOSED
    elif args.percent is not None:
        p = max(0.0, min(100.0, args.percent))
        q = Q_CLOSED + (Q_OPEN - Q_CLOSED) * p / 100.0
    else:
        q = args.rad

    q = max(Q_CLOSED - 0.002, min(Q_OPEN + 0.002, q))   # 允许 2 mrad 余量

    rclpy.init()
    node = GripperCmd()
    try:
        ok = node.send(q, args.effort)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
