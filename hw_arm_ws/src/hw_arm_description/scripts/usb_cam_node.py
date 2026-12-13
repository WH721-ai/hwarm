#!/usr/bin/env python3
"""把 USB 2D 相机发布成 ROS 2 图像话题 —— 让**多人/多程序同时看**

═══════════════════════════════════════════════════════════════════════════
为什么需要这个
═══════════════════════════════════════════════════════════════════════════
UVC 相机的硬限制：**一台相机同时只能被一个进程打开**。

    你在 camera_gui.py 里看  ->  我就读不到
    realsense-viewer 占着 D435 ->  我也读不到

所以正确做法不是"轮流看"，而是：

    **一个进程独占相机并发布成 ROS 话题**
            ↓
    任何数量的客户端订阅这个话题
            ↓
    你用 rqt_image_view 看，我用 rclpy 读，**同时**都行

本脚本就是这个"唯一持有者"。它只管发布，不管显示。

═══════════════════════════════════════════════════════════════════════════
话题
═══════════════════════════════════════════════════════════════════════════
    <ns>/image_raw                    sensor_msgs/Image   (bgr8)
    <ns>/image_raw/compressed         sensor_msgs/CompressedImage (jpeg)
    <ns>/camera_info                  sensor_msgs/CameraInfo

默认 ns = wrist，即 /wrist/image_raw。
内参需要标定，这里先发占位值（fx=fy=0 会被标记为未标定），
标定后可用 --fx --fy --cx --cy 覆盖，或加载 camera_info 文件。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # 腕部 2D 相机（HSX-260720-J）：节点会按 by-id 自动找
    python3 $HW_ARM_SCRIPTS/usb_cam_node.py

    # 指定设备 / 分辨率
    python3 $HW_ARM_SCRIPTS/usb_cam_node.py --device /dev/video0 --size 1280x720

    # 换命名空间
    python3 $HW_ARM_SCRIPTS/usb_cam_node.py --ns global

═══════════════════════════════════════════════════════════════════════════
看画面（两个终端，互不影响）
═══════════════════════════════════════════════════════════════════════════
    # 用户看：图形界面
    ros2 run rqt_image_view rqt_image_view

    # 或者命令行看帧率
    ros2 topic hz /wrist/image_raw
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time

import numpy as np

try:
    import cv2
except ImportError:
    print("❌ 找不到 cv2（sudo apt install python3-opencv）")
    sys.exit(2)

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo, CompressedImage
except ImportError:
    print("❌ 找不到 rclpy —— 先 source env.sh")
    sys.exit(2)

BY_ID_DIR = "/dev/v4l/by-id"


def find_by_id(prefix: str) -> str | None:
    """按 by-id 前缀找 index0 的采集节点（节点号插拔后会变）。"""
    if not os.path.isdir(BY_ID_DIR):
        return None
    for p in sorted(glob.glob(os.path.join(BY_ID_DIR, "*"))):
        name = os.path.basename(p)
        if name.startswith(prefix) and name.endswith("-video-index0"):
            real = os.path.realpath(p)
            if os.path.exists(real):
                return real
    return None


class UsbCamNode(Node):
    def __init__(self, args):
        super().__init__("usb_cam_node")
        self.args = args
        dev = args.device
        if not dev:
            for pre in ("usb-HSX-260720-J_Integrated_Camera",
                        "usb-_Integrated_Camera_0001"):
                dev = find_by_id(pre)
                if dev:
                    break
        if not dev or not os.path.exists(dev):
            raise RuntimeError(f"找不到相机设备（--device 指定，或用 --list 查）")
        self.dev = dev

        w, h = (int(x) for x in args.size.lower().split("x"))
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(
                f"打不开 {dev} —— 很可能被别的程序独占"
                f"（camera_gui.py / realsense-viewer / 别的 OpenCV 进程）")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        aw = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        ah = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.w, self.h = aw, ah

        qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        ns = args.ns.strip("/")
        self.pub_img = self.create_publisher(Image, f"/{ns}/image_raw", qos)
        self.pub_cmp = self.create_publisher(CompressedImage,
                                             f"/{ns}/image_raw/compressed", qos)
        self.pub_info = self.create_publisher(CameraInfo, f"/{ns}/camera_info", qos)

        self.info = self._make_info()

        period = 1.0 / max(args.fps, 1.0)
        self.create_timer(period, self.on_timer)
        self.n = 0
        self.t_last = time.time()

        self.get_logger().info(
            f"设备 {dev}  {aw}x{ah}  发布 /{ns}/image_raw  ({args.fps:.0f} Hz 目标)")
        self.get_logger().info(
            f"看画面： ros2 run rqt_image_view rqt_image_view")

    def _make_info(self) -> CameraInfo:
        m = CameraInfo()
        m.width, m.height = self.w, self.h
        m.distortion_model = "plumb_bob"
        m.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        fx = self.args.fx
        fy = self.args.fy if self.args.fy else self.args.fx
        cx = self.args.cx if self.args.cx else self.w / 2.0
        cy = self.args.cy if self.args.cy else self.h / 2.0
        m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return m

    def on_timer(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.n_fail = getattr(self, "n_fail", 0) + 1
            if self.n_fail % 30 == 1:
                self.get_logger().warn("读帧失败（第 %d 次），继续重试" % self.n_fail)
            return
        stamp = self.get_clock().now().to_msg()

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = self.args.frame_id
        img.height, img.width = frame.shape[:2]
        img.encoding = "bgr8"
        img.is_bigendian = 0
        img.step = img.width * 3
        img.data = frame.tobytes()
        self.pub_img.publish(img)

        if self.args.jpeg:
            ok2, buf = cv2.imencode(".jpg", frame,
                                    [int(cv2.IMWRITE_JPEG_QUALITY), self.args.jpeg])
            if ok2:
                cmp = CompressedImage()
                cmp.header = img.header
                cmp.format = "jpeg"
                cmp.data = buf.tobytes()
                self.pub_cmp.publish(cmp)

        self.info.header = img.header
        self.pub_info.publish(self.info)

        self.n += 1
        now = time.time()
        if now - self.t_last >= 5.0:
            fps = self.n / (now - self.t_last)
            self.get_logger().info(f"已发布 {self.n} 帧，实测 {fps:.1f} fps")
            self.n = 0
            self.t_last = now

    def destroy_node(self):
        try:
            self.cap.release()
        except Exception:      # noqa: BLE001
            pass
        super().destroy_node()


def list_devices():
    print("  /dev/video* 一览")
    for p in sorted(glob.glob("/dev/video*"),
                    key=lambda s: int(s.replace("/dev/video", ""))):
        i = int(p.replace("/dev/video", ""))
        try:
            with open(f"/sys/class/video4linux/video{i}/name", encoding="utf-8") as f:
                nm = f.read().strip()
        except OSError:
            nm = "?"
        byid = ""
        for link in glob.glob(os.path.join(BY_ID_DIR, "*")):
            if os.path.realpath(link) == p:
                byid = " <= " + os.path.basename(link)
                break
        print(f"    {p:<16}{nm}{byid}")
    print("\n  用 rqt_image_view 看话题：ros2 run rqt_image_view rqt_image_view")


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="列出设备后退出")
    ap.add_argument("--device", default="", help="/dev/videoN；留空按 by-id 找")
    ap.add_argument("--size", default="1280x720", help="分辨率，默认 1280x720")
    ap.add_argument("--fps", type=float, default=15.0, help="发布频率，默认 15")
    ap.add_argument("--ns", default="wrist", help="命名空间，默认 wrist")
    ap.add_argument("--frame-id", default="wrist_camera_optical_frame")
    ap.add_argument("--jpeg", type=int, default=80,
                    help="同时发布 JPEG 压缩，质量 1~100；0 = 不发")
    # 内参（标定后填；标定前留 0，下游会知道"未标定"）
    ap.add_argument("--fx", type=float, default=0.0)
    ap.add_argument("--fy", type=float, default=0.0)
    ap.add_argument("--cx", type=float, default=0.0)
    ap.add_argument("--cy", type=float, default=0.0)
    args = ap.parse_args()

    if args.list:
        list_devices()
        return 0

    rclpy.init()
    try:
        node = UsbCamNode(args)
    except RuntimeError as e:
        print(f"  ❌ {e}")
        rclpy.shutdown()
        return 2
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
