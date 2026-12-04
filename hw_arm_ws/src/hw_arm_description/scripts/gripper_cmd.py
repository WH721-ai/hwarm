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
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# 标定值（与 src/hw_arm_description/config/gripper_calibration.yaml 一致）
Q_CLOSED = 0.0
Q_OPEN = 1.47078
TOPIC = "/hw_arm_gripper_controller/commands"


class GripperCmd(Node):
    def __init__(self) -> None:
        super().__init__("hw_arm_gripper_cmd")
        self.pub = self.create_publisher(Float64MultiArray, TOPIC, 10)

    def send(self, q: float, hold: float) -> None:
        # 先等订阅者（控制器）出现，否则消息会丢
        t0 = time.time()
        while self.pub.get_subscription_count() == 0:
            if time.time() - t0 > 5.0:
                self.get_logger().error(
                    f"5 秒内没有订阅者 {TOPIC} —— 控制器没起或没激活？\n"
                    "  查：ros2 control list_controllers | grep gripper\n"
                    "  启：ros2 control switch_controllers --activate "
                    "hw_arm_gripper_controller")
                return
            time.sleep(0.1)
            rclpy.spin_once(self, timeout_sec=0.05)

        msg = Float64MultiArray()
        msg.data = [float(q)]
        # 连发几帧：ForwardCommandController 逐帧保持，多发几帧可避免
        # "刚激活时丢了第一帧 -> 一直停在旧位置"这种偶发现象
        n = max(1, int(hold / 0.05))
        for _ in range(n):
            self.pub.publish(msg)
            time.sleep(0.05)
            rclpy.spin_once(self, timeout_sec=0.0)
        self.get_logger().info(f"已发 gripper_joint = {q:+.4f} rad "
                               f"（{q - Q_CLOSED:+.1f}% 行程，共 {n} 帧）")


def main() -> int:
    ap = argparse.ArgumentParser(description="夹爪开合（位置命令，无力控）")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--open", action="store_true", help="全开")
    g.add_argument("--close", action="store_true", help="全闭")
    g.add_argument("--percent", type=float, help="0=全闭 100=全开")
    g.add_argument("--rad", type=float, help="直接给电机角度（rad）")
    ap.add_argument("--hold", type=float, default=1.0,
                    help="持续发布秒数，默认 1.0")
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
        node.send(q, args.hold)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
