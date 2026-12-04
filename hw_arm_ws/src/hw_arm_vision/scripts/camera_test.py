#!/usr/bin/env python3
"""两路相机独立图像测试 —— 分别验证「腕部 D435」和「全局 720p」

这是接入 OpenRUA 之前必须先跑通的一步：**两台相机各自能不能出图、画质够不够**。
不做标定、不做配准、不碰机械臂。

用法
────
    # ① 两台都测（默认）
    ros2 run hw_arm_vision camera_test.py

    # ② 只测一台
    ros2 run hw_arm_vision camera_test.py --only wrist
    ros2 run hw_arm_vision camera_test.py --only overhead

    # ③ 各存 3 张到指定目录，方便肉眼比对
    ros2 run hw_arm_vision camera_test.py --frames 3 --outdir /tmp/camtest

    # ④ 顺带测深度（只对腕部有意义）
    ros2 run hw_arm_vision camera_test.py --only wrist --depth

输出
────
    · 每台相机一张「拼图」：亮度直方图 + 中心裁剪 + 满幅缩略
    · 关键统计：分辨率 / 帧率 / 均值亮度 / 过曝比例 / 全黑比例 / 模糊度
    · 深度（若 --depth）：有效像素比例 / 中位深度 / 5%~95% 分位

判据（什么算"能用"）
────────────────────
    均值亮度        40 ~ 200       （<40 太暗，>200 过曝）
    过曝像素比例    < 5%           （反光/直射光会让深度完全失效）
    全黑像素比例    < 5%
    模糊度(Laplacian方差)  > 100    （<100 说明对焦不上或手抖）
    depth 有效比例  > 60%
"""

from __future__ import annotations

import argparse
import os
import statistics
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

# 默认话题（与 hw_arm_vision 的两个 launch 对应）
DEFAULT_TOPICS = {
    "wrist": {
        "color": "/d435/color/image_raw",
        "depth": "/d435/aligned_depth_to_color/image_raw",
        "info": "/d435/color/camera_info",
        "has_depth": True,
    },
    "overhead": {
        "color": "/overhead/image_raw",
        "depth": None,
        "info": "/overhead/camera_info",
        "has_depth": False,
    },
}


class CamProbe(Node):
    """尽量用 best_effort —— 相机驱动几乎都是 best_effort 的。"""

    def __init__(self, topics):
        super().__init__("hw_arm_camera_test")
        self.bridge = CvBridge()
        self.frames = {}
        self.infos = {}

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        for key, topic in topics.items():
            if not topic:
                continue
            if key.endswith("_info"):
                self.create_subscription(
                    CameraInfo, topic,
                    lambda m, k=key: self.infos.__setitem__(k, m), qos)
            else:
                self.create_subscription(
                    Image, topic,
                    lambda m, k=key: self.frames.__setitem__(k, m), qos)

    def wait_for(self, key: str, timeout: float) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if key in self.frames:
                return True
        return False


# ─────────────────────────────────────────────────────────────────────────────
def analyse(img_bgr: np.ndarray) -> dict:
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    total = float(h * w)
    return {
        "w": w, "h": h,
        "mean": float(gray.mean()),
        "over": float((gray > 250).sum()) / total * 100.0,
        "black": float((gray < 5).sum()) / total * 100.0,
        "lap": float(cv2.Laplacian(gray, cv2.CV_64F).var()),
        "color_std": float(img_bgr.reshape(-1, 3).std(axis=0).mean()),
    }


def verdict(st: dict) -> list:
    """返回不合格项（空列表 = 通过）。"""
    bad = []
    if not (40 <= st["mean"] <= 200):
        bad.append(f"亮度 {st['mean']:.0f} 不在 40~200")
    if st["over"] >= 5.0:
        bad.append(f"过曝 {st['over']:.1f}% ≥ 5%")
    if st["black"] >= 5.0:
        bad.append(f"全黑 {st['black']:.1f}% ≥ 5%")
    if st["lap"] < 100.0:
        bad.append(f"模糊(Laplacian方差 {st['lap']:.0f}) < 100")
    return bad


def make_contact_sheet(img_bgr, st, name, path):
    """拼一张检查图：原图缩略 + 中心裁剪 + 直方图。"""
    h, w = img_bgr.shape[:2]
    thumb = cv2.resize(img_bgr, (480, int(480 * h / w)))
    ch, cw = int(h * 0.35), int(w * 0.35)
    crop = img_bgr[(h - ch) // 2:(h + ch) // 2, (w - cw) // 2:(w + cw) // 2]
    crop = cv2.resize(crop, (480, int(480 * crop.shape[0] / crop.shape[1])))

    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    hist = cv2.calcHist([gray], [0], None, [64], [0, 256]).flatten()
    hist_img = np.zeros((200, 512, 3), np.uint8)
    if hist.max() > 0:
        hn = (hist / hist.max() * 190).astype(int)
        for i, v in enumerate(hn):
            cv2.rectangle(hist_img, (i * 8, 200 - v), (i * 8 + 7, 200),
                          (80, 200, 80), -1)
    cv2.putText(hist_img, "histogram (0-255)", (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)

    lines = [
        f"{name}  {st['w']}x{st['h']}",
        f"mean={st['mean']:.1f}  over={st['over']:.2f}%  black={st['black']:.2f}%",
        f"lap_var={st['lap']:.0f}  color_std={st['color_std']:.1f}",
    ]
    for i, ln in enumerate(lines):
        cv2.putText(hist_img, ln, (8, 40 + i * 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1, cv2.LINE_AA)

    row1 = np.hstack([thumb, crop] if thumb.shape[0] == crop.shape[0]
                     else [thumb, cv2.resize(crop, (480, thumb.shape[0]))])
    canvas = np.hstack([
        cv2.resize(row1, (480, 200)),
        hist_img,
    ])
    cv2.imwrite(path, canvas)
    return path


# ─────────────────────────────────────────────────────────────────────────────
def test_one(name, spec, args, bridge_hold):
    node = CamProbe({"color": spec["color"],
                     "info": spec["info"],
                     "depth": spec["depth"] if args.depth else None})

    print(f"\n{'─' * 66}")
    print(f" {name}   color={spec['color']}")
    if not node.wait_for("color", args.timeout):
        print(f"  ❌ {args.timeout:.0f}s 内没有彩色帧")
        print(f"     查：ros2 topic hz {spec['color']}")
        if spec["has_depth"]:
            print("         相机插在 USB3 口吗？USB2 下 D435 的彩色和点云出不来")
        else:
            print("         全局相机驱动起了吗？（hw_arm_vision overhead.launch.py）")
            print("         需要先装：sudo apt install -y ros-jazzy-v4l2-camera")
        node.destroy_node()
        return False

    msg = node.frames["color"]
    img = bridge_hold.imgmsg_to_cv2(msg, "bgr8")
    st = analyse(img)
    st["frame_id"] = msg.header.frame_id
    bad = verdict(st)

    print(f"  帧: {st['w']}x{st['h']}  frame_id='{st['frame_id']}'  "
          f"encoding={msg.encoding}")
    print(f"  亮度 mean={st['mean']:.1f}  过曝={st['over']:.2f}%  "
          f"全黑={st['black']:.2f}%  模糊度={st['lap']:.0f}")

    # 帧率
    fps = None
    if args.fps and args.fps_window > 0:
        cnt = 0
        t0 = time.time()
        base = node.frames["color"]
        while time.time() - t0 < args.fps_window and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.frames.get("color") is not base:
                cnt += 1
                base = node.frames["color"]
        fps = cnt / (time.time() - t0)
        print(f"  帧率 ≈ {fps:.1f} Hz")

    # 内参
    info = node.infos.get("info")
    if info is not None:
        k = list(info.k)
        fx, fy = k[0], k[4]
        if fx > 0 and fy > 0:
            print(f"  内参 fx={fx:.1f} fy={fy:.1f} cx={k[2]:.1f} cy={k[5]:.1f}  ✅")
        else:
            print("  内参 fx/fy = 0  ⚠️ 未标定，像素→射线做不了"
                  "（config 里填 camera_info_url）")
    else:
        print("  没有 camera_info ⚠️")

    # 深度
    if args.depth and spec["has_depth"]:
        if node.wait_for("depth", 5.0):
            dep = node.frames["depth"]
            try:
                d = bridge_hold.imgmsg_to_cv2(dep, "passthrough")
            except Exception as e:                        # noqa: BLE001
                print(f"  深度解码失败：{e}")
                d = None
            if d is not None:
                dd = d.astype(np.float32)
                if dep.encoding == "16UC1":
                    dd *= 0.001
                valid = np.isfinite(dd) & (dd > 0)
                frac = valid.sum() / dd.size * 100.0
                print(f"  深度 {dep.encoding}  有效 {frac:.1f}%", end="")
                if frac > 1:
                    v = dd[valid]
                    print(f"  中位 {np.median(v):.3f} m  "
                          f"5%~95% [{np.percentile(v,5):.3f}, "
                          f"{np.percentile(v,95):.3f}] m")
                    if frac < 60:
                        print("    ⚠️ 有效比例 < 60% —— 反光/深色表面或距离过近"
                              "（D435 最小约 0.2~0.3 m）")
                else:
                    print("    ❌ 几乎没有有效深度")
        else:
            print("  深度: 5 s 内没有帧 ⚠️")

    # 存盘
    if args.outdir:
        os.makedirs(args.outdir, exist_ok=True)
        for i in range(max(1, args.frames)):
            if i and not node.wait_for("color", 3.0):
                break
            if i:
                img = bridge_hold.imgmsg_to_cv2(node.frames["color"], "bgr8")
            raw = os.path.join(args.outdir, f"{name}_{i:02d}.png")
            cv2.imwrite(raw, img)
            if i == 0:
                sheet = make_contact_sheet(
                    img, st, name,
                    os.path.join(args.outdir, f"{name}_sheet.png"))
                print(f"  已存 {raw}")
                print(f"  已存 {sheet}（拼图，便于肉眼检查）")
            else:
                print(f"  已存 {raw}")

    if bad:
        print(f"  ⚠️ 不合格：{'；'.join(bad)}")
    else:
        print("  ✅ 通过")
    node.destroy_node()
    return not bad


def main():
    ap = argparse.ArgumentParser(
        description="两路相机独立图像测试（只读，不碰机械臂）")
    ap.add_argument("--only", choices=["wrist", "overhead"], default=None,
                    help="只测一台；默认两台都测")
    ap.add_argument("--depth", action="store_true",
                    help="顺带测深度（只对腕部 D435 有意义）")
    ap.add_argument("--fps", action="store_true", default=True,
                    help="测帧率（默认开）")
    ap.add_argument("--no-fps", dest="fps", action="store_false")
    ap.add_argument("--fps-window", type=float, default=3.0,
                    help="测帧率的秒数，默认 3")
    ap.add_argument("--frames", type=int, default=1,
                    help="每台相机存几张图，默认 1")
    ap.add_argument("--outdir", default="",
                    help="存图目录；留空则只打印统计不存盘")
    ap.add_argument("--timeout", type=float, default=15.0,
                    help="等首帧的秒数，默认 15")
    args = ap.parse_args()

    names = [args.only] if args.only else ["wrist", "overhead"]

    rclpy.init()
    bridge = CvBridge()
    results = {}
    try:
        for n in names:
            results[n] = test_one(n, DEFAULT_TOPICS[n], args, bridge)
    finally:
        rclpy.shutdown()

    print(f"\n{'═' * 66}")
    for n, ok in results.items():
        print(f"  {n:<10} {'✅ 通过' if ok else '❌ 不合格'}")
    print(f"{'═' * 66}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
