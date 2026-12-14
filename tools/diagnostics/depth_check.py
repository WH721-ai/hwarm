#!/usr/bin/env python3
"""量 D435 的深度：够不够用、离桌面多远、内参多少

═══════════════════════════════════════════════════════════════════════════
为什么需要这个脚本
═══════════════════════════════════════════════════════════════════════════
腕部相机装在手末端，抓取时离桌面/物料可能只有 10~15 cm。
而 D435 的 Min-Z（近距离下限）实测是：

    1280x720  ->  ~0.28 m
     848x480  ->  ~0.25 m
     640x480  ->  ~0.20 m

**低于 Min-Z 的像素会返回 0（无效）**，深度图整片发黑。
所以在装上去之前，必须先量清楚：
    · 腕部到桌面 / 物料到底多远
    · 有效像素占多少
如果不够，要么加垫块把相机抬高、要么换 D405（Min-Z 7 cm）。

═══════════════════════════════════════════════════════════════════════════
先起相机（另开一个终端，保持运行）
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    ros2 launch realsense2_camera rs_launch.py \\
        enable_color:=true enable_depth:=true align_depth.enable:=true \\
        enable_infra:=false enable_infra1:=false enable_infra2:=false \\
        depth_module.depth_profile:=640x480x30 \\
        rgb_camera.color_profile:=640x480x30

⚠️ 话题名是 **/camera/camera/...**（namespace `camera` + 节点名 `camera`），
   不是 /camera/...。这一点踩过坑：`ros2 topic echo /camera/depth/camera_info`
   会说 "does not appear to be published yet"。

⚠️ 一定要 `enable_infra1/2:=false`：日志里
       Set ROS param depth_module.infra_profile to default: 848x480x30
       XXX Hardware Notification:Depth stream start failure ... Hardware Error
   就是 infra 被留在 848x480、和深度 640x480 不匹配引起的。

═══════════════════════════════════════════════════════════════════════════
然后跑本脚本
═══════════════════════════════════════════════════════════════════════════
    python3 $HW_ARM_DIAGNOSTICS/depth_check.py
    python3 $HW_ARM_DIAGNOSTICS/depth_check.py --topic /camera/depth/image_rect_raw
    python3 $HW_ARM_DIAGNOSTICS/depth_check.py --out /tmp/d435

输出：
    · 分辨率 / 内参 / 换算出来的水平垂直视场角
    · 有效像素比例、深度分位数、画面中心 40x40 的中位距离
    · 按 3 m 归一化的伪彩色图 depth_vis.png（黑色 = 无效）
    · 原始深度 depth_raw.npy（uint16，单位 mm）
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np

DEFAULT_TOPIC = "/camera/camera/depth/image_rect_raw"


def _grab_one_color(node, depth_topic: str, timeout: float):
    """从深度话题推出彩色话题，抓一帧 RGB（失败返回 None）。"""
    import time
    try:
        from sensor_msgs.msg import Image
        from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy)
    except ImportError:
        return None
    import numpy as np
    hold: dict = {}
    qos = QoSProfile(depth=3, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT)

    def cb(msg):
        if "c" in hold or msg.encoding not in ("rgb8", "bgr8"):
            return
        a = np.frombuffer(msg.data, np.uint8)
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        hold["c"] = a.copy() if msg.encoding == "rgb8" else a[:, :, ::-1].copy()

    prefix = depth_topic.rsplit("/", 2)[0]          # 去掉 /depth/image_rect_raw
    color_topic = prefix + "/color/image_raw"
    node.create_subscription(Image, color_topic, cb, qos)
    t0 = time.time()
    while "c" not in hold and time.time() - t0 < timeout:
        import rclpy
        rclpy.spin_once(node, timeout_sec=0.05)
    return hold.get("c")


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--out", default="/tmp/d435", help="输出前缀")
    ap.add_argument("--timeout", type=float, default=10.0, help="等帧超时（秒）")
    ap.add_argument("--warmup", type=int, default=15,
                    help="丢掉前 N 帧（自动曝光/深度预热）")
    ap.add_argument("--far", type=float, default=3.0,
                    help="伪彩归一化的上限（米）")
    ap.add_argument("--no-save", action="store_true", help="不写文件")
    ap.add_argument("--overlay", action="store_true",
                    help="同时抓彩色，把「没有深度」的区域涂红盖在彩图上"
                         "（判断安装角度好不好用这个）")
    args = ap.parse_args()

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                               HistoryPolicy)
        from sensor_msgs.msg import Image, CameraInfo
    except ImportError:
        print("❌ 找不到 rclpy / sensor_msgs —— 先 source env.sh")
        return 2

    try:
        import cv2
    except ImportError:
        cv2 = None

    rclpy.init()
    node = Node("depth_check")
    qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT)

    state: dict = {"n": 0, "depth": None, "info": None, "enc": "",
                   "shape": None, "frame": ""}

    def on_depth(msg):
        state["n"] += 1
        if state["n"] <= args.warmup:
            return
        if state["depth"] is not None:
            return
        if msg.encoding not in ("16UC1", "mono16"):
            state["enc"] = msg.encoding
            return
        a = np.frombuffer(msg.data, dtype=np.uint16)
        rows = msg.step // 2
        a = a.reshape(msg.height, rows)[:, :msg.width]
        state["depth"] = a.copy()
        state["shape"] = (msg.height, msg.width)
        state["frame"] = msg.header.frame_id

    def on_info(msg):
        if state["info"] is None:
            state["info"] = msg

    sub_d = node.create_subscription(Image, args.topic, on_depth, qos)
    sub_i = node.create_subscription(
        CameraInfo, args.topic.rsplit("/", 1)[0] + "/camera_info", on_info, qos)

    import time
    t0 = time.time()
    got_info = False
    print(f"  订阅 {args.topic} …（最多等 {args.timeout:.0f}s）")
    while time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if state["info"] is not None:
            got_info = True
        if state["depth"] is not None and got_info:
            break

    # ⚠️ 彩色必须在 destroy_node 之前抢，否则 node handle 已失效
    color_img = None
    if args.overlay and cv2 is not None:
        color_img = _grab_one_color(node, args.topic, args.timeout)

    node.destroy_node()
    rclpy.shutdown()

    if state["depth"] is None:
        if state["enc"]:
            print(f"  ❌ 收到的深度编码是 {state['enc']}，"
                  f"只支持 16UC1/mono16。换个 topic 试试对齐后的深度：")
            print(f"     --topic /camera/camera/aligned_depth_to_color/image_raw")
        else:
            print("  ❌ 没收到深度帧")
            print(f"     收到的帧数 = {state['n']}")
            print("     常见原因：")
            print("       · 相机节点没起 / 已退出")
            print("       · 话题名不对（是 /camera/camera/... 不是 /camera/...）")
            print("       · infra 流没关，深度启动报 Hardware Error")
        return 1

    d = state["depth"]
    h, w = state["shape"]
    v = d.astype(np.float64) * 0.001

    # ⚠️ D435 的"无效"有两种写法，都必须排掉：
    #     0       -> 没有回波（太近低于 Min-Z / 全黑 / 镜面）
    #     65535   -> Z16 的哨兵值，直接按米算会变成 65.535 m
    # 2026-12-06 实测：只用 v>0 过滤时 max 报出 65.535 m，就是漏掉的哨兵。
    mask = (d != 0) & (d != 65535) & (v < 10.0)
    valid = v[mask]

    print()
    print(f"  ── 深度帧 ──")
    print(f"     分辨率 {w}x{h}   frame_id={state['frame']}")
    if state["info"] is not None:
        k = state["info"].k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        fovx = 2.0 * np.degrees(np.arctan(w / 2.0 / fx))
        fovy = 2.0 * np.degrees(np.arctan(h / 2.0 / fy))
        print(f"     内参 fx={fx:.2f} fy={fy:.2f} cx={cx:.2f} cy={cy:.2f}")
        print(f"     视场角 水平 {fovx:.1f}°  垂直 {fovy:.1f}°")
        print(f"     在 1 m 处覆盖 {w / fx:.3f} x {h / fy:.3f} m")

    print()
    print(f"  ── 有效性 ──")
    pct = mask.mean() * 100.0
    n_zero = int((d == 0).sum())
    n_sent = int((d == 65535).sum())
    print(f"     有效像素 {pct:.1f}%  （< 30% 基本不可用）")
    print(f"     其中 d==0（无回波） {n_zero} ({(d == 0).mean() * 100:.1f}%)，"
          f"d==65535（哨兵） {n_sent} ({(d == 65535).mean() * 100:.1f}%)")
    if len(valid) == 0:
        print("     ❌ 全无效 —— 相机可能贴得太近（低于 Min-Z）或对着纯黑/镜面")
        return 1
    print(f"     距离 min={valid.min():.3f}  p1={np.percentile(valid, 1):.3f}  "
          f"中位={np.median(valid):.3f}  p99={np.percentile(valid, 99):.3f}  "
          f"max={valid.max():.3f} m")

    cy0, cx0 = h // 2, w // 2
    pm = mask[cy0 - 20:cy0 + 20, cx0 - 20:cx0 + 20]
    patch = v[cy0 - 20:cy0 + 20, cx0 - 20:cx0 + 20]
    pv = patch[pm]
    if len(pv):
        print(f"     画面中心 40x40：有效 {len(pv)}/{patch.size}，"
              f"中位距离 {np.median(pv):.3f} m")
    else:
        print(f"     画面中心 40x40：**没有有效深度**")

    # 近距告警
    if valid.min() < 0.20:
        print(f"     ⚠️ 最近有效深度 {valid.min():.3f} m 已经接近 D435 的 Min-Z"
              f"（640x480 约 0.20 m）")
    if pct < 30:
        print(f"     ⚠️ 有效像素只有 {pct:.1f}% —— 大概率相机离得太近")

    # ── 按行统计：判断是不是"掠射角"导致没有深度 ──
    rows = np.where(mask.any(axis=1))[0]
    if len(rows):
        print()
        print(f"  ── 有深度的行范围 ──")
        print(f"     y = {rows.min()} ~ {rows.max()}（共 {len(rows)}/{h} 行）")
        if rows.max() < h - 1:
            print(f"     画面**下方 {h - rows.max() - 1} 行完全没有深度**")
            print(f"     ⚠️ 这通常不是「太近」，而是**掠射角**：相机几乎平行于桌面扫，")
            print(f"        IR 散斑反射不回接收器。把相机再往下俯 30~40° 就能解决。")

    # ── 彩色叠加：红色 = 没有深度 ──
    if color_img is not None:
        c = color_img
        if c.shape[:2] == mask.shape:
            ov = c.copy()
            ov[~mask] = (0.35 * ov[~mask].astype(np.float64)
                         + 0.65 * np.array([220, 40, 40])).astype(np.uint8)
            path = args.out + "_nodepth_overlay.png"
            os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
            cv2.imwrite(path, ov[:, :, ::-1])       # RGB -> BGR 供 cv2 写盘
            print(f"\n     已存 {path}（红色 = 没有深度）")

    if not args.no_save:
        base = args.out
        os.makedirs(os.path.dirname(os.path.abspath(base)) or ".", exist_ok=True)
        np.save(base + "_depth_raw.npy", d)
        if cv2 is not None:
            vis = np.clip(v / args.far * 255.0, 0, 255).astype(np.uint8)
            vis = cv2.applyColorMap(vis, cv2.COLORMAP_JET)
            vis[~mask] = (0, 0, 0)
            cv2.imwrite(base + "_depth_vis.png", vis)
            print(f"\n     已存 {base}_depth_vis.png（黑 = 无效）")
        print(f"     已存 {base}_depth_raw.npy（uint16, mm）")

    return 0


if __name__ == "__main__":
    sys.exit(main())
