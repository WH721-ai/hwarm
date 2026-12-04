#!/usr/bin/env python3
"""点云探针：把 D435 的点云转到 base_link，检查它落在哪里。

这是**验证手眼标定对不对**的核心工具。用法：

    # 前提：机器人起来了（有 TF：base_link -> tool0 -> d435_link -> ..._
    #       相机起来了（有 /d435/depth/color/points）
    ros2 run hw_arm_vision pointcloud_probe.py

    # 把当前一帧存成 PLY，用 MeshLab/CloudCompare 看
    ros2 run hw_arm_vision pointcloud_probe.py --save-frame /tmp/pc.ply

    # 只看 z=0 附近（桌面）的点
    ros2 run hw_arm_vision pointcloud_probe.py --z-max 0.05

判据（标定正确时应该看到）：
    · 桌面点云的 z 中位数 ≈ 0（如果你的桌面就是 base_link 的 xy 平面）
    · 点云质心在机械臂前方 0.3~0.6 m 内
    · 同一物体在相机下和 base_link 下的尺寸一致（转 TF 不应改变形状）

⚠️ 这个脚本**只读**，不发任何运动命令。
"""

import argparse
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                       QoSReliabilityPolicy, QoSProfile)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros


def _quat_to_R(q):
    x, y, z, w = q
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def save_ply(path, pts, colors=None):
    """最简 PLY：ASCII，不依赖 open3d。"""
    n = len(pts)
    with open(path, "w", encoding="ascii") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {n}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        if colors is not None:
            f.write("property uchar red\nproperty uchar green\n"
                    "property uchar blue\n")
        f.write("end_header\n")
        if colors is None:
            for p in pts:
                f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")
        else:
            for p, c in zip(pts, colors):
                f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} "
                        f"{int(c[0])} {int(c[1])} {int(c[2])}\n")


class Probe(Node):
    def __init__(self, topic, target_frame, timeout_s, max_points, zmin, zmax):
        super().__init__("hw_arm_pc_probe")
        self.target = target_frame
        self.timeout_s = timeout_s
        self.max_points = max_points
        self.zmin, self.zmax = zmin, zmax
        self.msg = None

        # 点云是 best-effort + volatile，用 SensorDataQoS 的等价配置
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(PointCloud2, topic, self._on_pc, qos)
        self.buf = tf2_ros.Buffer()
        self.lis = tf2_ros.TransformListener(self.buf, self)
        self.topic = topic

    def _on_pc(self, msg):
        if self.msg is None:
            self.msg = msg
            self.get_logger().info(
                f"收到点云：{msg.width}x{msg.height}，frame={msg.header.frame_id}")

    def transform(self):
        if self.msg is None:
            return None, "还没收到点云"
        src = self.msg.header.frame_id
        try:
            tf = self.buf.lookup_transform(
                self.target, src, rclpy.time.Time.from_msg(self.msg.header.stamp),
                timeout=rclpy.duration.Duration(seconds=self.timeout_s))
        except Exception as e:                               # noqa: BLE001
            return None, (f"TF {self.target} -> {src} 失败：{e}\n"
                          f"  常见原因：URDF 没 include d435_mount.xacro，"
                          f"或 robot_state_publisher 没起")
        t = tf.transform.translation
        q = tf.transform.rotation
        R = _quat_to_R([q.x, q.y, q.z, q.w])
        return (R, np.array([t.x, t.y, t.z])), None


def main():
    ap = argparse.ArgumentParser(description="点云 -> base_link 探针（只读）")
    ap.add_argument("--topic", default="/d435/depth/color/points")
    ap.add_argument("--target-frame", default="base_link")
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("--max-points", type=int, default=200000)
    ap.add_argument("--z-min", type=float, default=-1e9, help="只统计 z >= 此值")
    ap.add_argument("--z-max", type=float, default=1e9, help="只统计 z <= 此值")
    ap.add_argument("--save-frame", default="", help="把变换后的点云存成 PLY")
    args = ap.parse_args()

    rclpy.init()
    node = Probe(args.topic, args.target_frame, args.timeout,
                 args.max_points, args.z_min, args.z_max)

    print(f"等待点云 {args.topic} ...")
    t0 = node.get_clock().now()
    while rclpy.ok() and node.msg is None:
        rclpy.spin_once(node, timeout_sec=0.2)
        if (node.get_clock().now() - t0).nanoseconds / 1e9 > 20.0:
            print(f"❌ 20 s 内没收到 {args.topic}")
            print("   检查：相机起了吗？话题名对吗？（ros2 topic list | grep points）")
            node.destroy_node()
            rclpy.shutdown()
            return 1

    tr, err = node.transform()
    if err:
        print(f"❌ {err}")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    R, t = tr
    print(f"TF {node.msg.header.frame_id} -> {args.target_frame}: "
          f"t=[{t[0]:+.4f} {t[1]:+.4f} {t[2]:+.4f}] m")

    # 读点
    pts = []
    cols = []
    has_rgb = any(f.name == "rgb" for f in node.msg.fields)
    for i, p in enumerate(point_cloud2.read_points(
            node.msg, field_names=("x", "y", "z", "rgb") if has_rgb else ("x", "y", "z"),
            skip_nans=True)):
        xyz = (p[0], p[1], p[2])
        if not np.all(np.isfinite(xyz)):
            continue
        pts.append(xyz)
        if has_rgb:
            c = p[3]
            ci = int(c) if isinstance(c, (int, np.integer)) else 0
            cols.append(((ci >> 16) & 0xFF, (ci >> 8) & 0xFF, ci & 0xFF))
        if len(pts) >= args.max_points:
            break

    if not pts:
        print("❌ 点云里没有有效点")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    P = np.asarray(pts, dtype=np.float64)
    print(f"\n相机系：{len(P)} 点")
    print(f"  x [{P[:,0].min():+.3f}, {P[:,0].max():+.3f}]  "
          f"y [{P[:,1].min():+.3f}, {P[:,1].max():+.3f}]  "
          f"z [{P[:,2].min():+.3f}, {P[:,2].max():+.3f}]")

    Q = (R @ P.T).T + t
    if args.z_min > -1e8 or args.z_max < 1e8:
        keep = (Q[:, 2] >= args.z_min) & (Q[:, 2] <= args.z_max)
        Q = Q[keep]
        if has_rgb and cols:
            cols = [c for c, k in zip(cols, keep) if k]
        print(f"  按 z 过滤后剩 {len(Q)} 点")

    if len(Q) < 10:
        print("❌ 过滤后点太少")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print(f"\n{args.target_frame} 系：{len(Q)} 点")
    print(f"  x [{Q[:,0].min():+.3f}, {Q[:,0].max():+.3f}]  "
          f"y [{Q[:,1].min():+.3f}, {Q[:,1].max():+.3f}]  "
          f"z [{Q[:,2].min():+.3f}, {Q[:,2].max():+.3f}]")
    print(f"  质心 = [{Q[:,0].mean():+.4f} {Q[:,1].mean():+.4f} {Q[:,2].mean():+.4f}] m")
    print(f"  z 中位数 = {np.median(Q[:,2]):+.4f} m")

    ext = Q.max(axis=0) - Q.min(axis=0)
    print(f"  包围盒尺寸 = [{ext[0]*1000:.0f} {ext[1]*1000:.0f} {ext[2]*1000:.0f}] mm")
    print("\n判据：")
    print("  · 桌面点云的 z 中位数应接近 0（若 base_link 的 xy 平面就是桌面）")
    print("  · 质心应在机械臂前方 0.3~0.6 m")
    print("  · 若 z 中位数偏了几厘米 ⇒ 手眼标定或相机安装 xyz 不对")

    if args.save_frame:
        save_ply(args.save_frame, Q, cols if (has_rgb and cols and len(cols) == len(Q)) else None)
        print(f"\n✅ 已存 {args.save_frame}（{len(Q)} 点，PLY ASCII）")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
