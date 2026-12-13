#!/usr/bin/env python3
"""把 ROS 图像话题变成网页视频 —— **你和 AI 同时都能看**

═══════════════════════════════════════════════════════════════════════════
为什么不用 rqt_image_view
═══════════════════════════════════════════════════════════════════════════
rqt_image_view 能用，但它依赖 Qt + 话题发现，实测容易卡在
"下拉框是空的 / 选中了也是一片灰"。

而且它的设计前提是"**一台机器前的一个人**看"，不适合"人和 AI 一起看"。

═══════════════════════════════════════════════════════════════════════════
这个脚本做什么
═══════════════════════════════════════════════════════════════════════════
    订阅一个或多个 ROS 图像话题
            ↓
    在本地起一个极小的 HTTP 服务（只用 Python 标准库）
            ↓
    ┌──────────────────────────────────────────┐
    │ 你用浏览器打开  http://127.0.0.1:8080/   │  实时视频
    │ 我用 curl 取   http://.../xxx/snapshot.jpg │  单帧
    └──────────────────────────────────────────┘
    **同一个数据源，互不干扰**

⚠️ 关键：相机本身还是被**唯一一个进程**（realsense2_camera / usb_cam_node）占着，
   本脚本只是**订阅话题**，所以不会和它们抢设备。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # 看默认的几路（自动挑存在的）
    python3 $HW_ARM_SCRIPTS/cam_web_view.py

    # 指定话题和端口
    python3 $HW_ARM_SCRIPTS/cam_web_view.py \
        --topic "global=/camera/camera/color/image_raw" \
        --topic "depth=/camera/camera/depth/image_rect_raw" \
        --port 8080

然后浏览器打开：

    http://127.0.0.1:8080/             <- 索引页，列出所有相机
    http://127.0.0.1:8080/global       <- 全局相机实时视频（MJPEG）
    http://127.0.0.1:8080/global/snapshot.jpg   <- 单帧（AI 用这个）

═══════════════════════════════════════════════════════════════════════════
AI 侧怎么取帧
═══════════════════════════════════════════════════════════════════════════
    curl -s http://127.0.0.1:8080/global/snapshot.jpg -o /tmp/g.jpg
    curl -s http://127.0.0.1:8080/global/frame.png    -o /tmp/g.png

深度的默认编码是 16UC1，网页上做了伪彩色；原始数据用
    curl -s http://127.0.0.1:8080/depth/raw.npy -o /tmp/d.npy
"""

from __future__ import annotations

import argparse
import io
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

try:
    import cv2
except ImportError:
    print("❌ 找不到 cv2（sudo apt install python3-opencv）")
    sys.exit(2)

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                           HistoryPolicy, DurabilityPolicy)
    from sensor_msgs.msg import Image
except ImportError:
    print("❌ 找不到 rclpy —— 先 source env.sh")
    sys.exit(2)


DEFAULT_TOPICS = [
    ("global", "/camera/camera/color/image_raw"),
    ("global_depth", "/camera/camera/depth/image_rect_raw"),
    ("wrist", "/wrist/image_raw"),
]


class FrameHub:
    """线程安全的"最新帧"仓库。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.frames: dict[str, dict] = {}   # name -> {jpeg, png, raw, shape, enc, stamp, fps}
        self.counts: dict[str, int] = {}

    def update(self, name: str, bgr: np.ndarray | None, raw: np.ndarray | None,
               enc: str, stamp: float):
        with self.lock:
            d = self.frames.setdefault(name, {})
            if bgr is not None:
                ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                if ok:
                    d["jpeg"] = buf.tobytes()
                ok, buf = cv2.imencode(".png", bgr)
                if ok:
                    d["png"] = buf.tobytes()
                d["shape"] = bgr.shape
            if raw is not None:
                d["raw"] = raw
            d["enc"] = enc
            d["stamp"] = stamp
            self.counts[name] = self.counts.get(name, 0) + 1

    def get(self, name: str) -> dict:
        with self.lock:
            return dict(self.frames.get(name, {}))

    def names(self):
        with self.lock:
            return sorted(self.frames.keys())


HUB = FrameHub()


class ImageNode(Node):
    def __init__(self, topics: list[tuple[str, str]], depth_far: float):
        super().__init__("cam_web_view")
        self.depth_far = depth_far
        # 图像话题常见是 BEST_EFFORT / VOLATILE；用兼容性最好的配置
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        # 也订阅一份 RELIABLE，兼容 realsense 的 TRANSIENT_LOCAL 发布
        qos2 = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
        self.ok = []
        for name, topic in topics:
            cb = self._make_cb(name)
            self.create_subscription(Image, topic, cb, qos)
            self.create_subscription(Image, topic, cb, qos2)
            self.ok.append((name, topic))
            self.get_logger().info(f"订阅 {name:<14} {topic}")

    def _make_cb(self, name: str):
        def cb(msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            enc = msg.encoding
            raw = None
            bgr = None
            if enc in ("rgb8", "bgr8"):
                a = np.frombuffer(msg.data, np.uint8)
                a = a.reshape(msg.height, msg.step)[:, :msg.width * 3]
                a = a.reshape(msg.height, msg.width, 3)
                bgr = np.ascontiguousarray(a[:, :, ::-1]) if enc == "rgb8" else np.ascontiguousarray(a)
                if bgr.shape[0] != msg.height or bgr.shape[1] != msg.width:
                    bgr = bgr[:msg.height, :msg.width]
            elif enc in ("16UC1", "mono16"):
                a = np.frombuffer(msg.data, np.uint16)
                a = a.reshape(msg.height, msg.step // 2)[:, :msg.width]
                raw = a.copy()
                v = a.astype(np.float32) * 0.001
                mask = (a != 0) & (a != 65535) & (v < 10.0)
                vis = np.clip(v / self.depth_far * 255.0, 0, 255).astype(np.uint8)
                vis = cv2.applyColorMap(vis, cv2.COLORMAP_JET)
                vis[~mask] = (0, 0, 0)
                bgr = vis
            elif enc in ("mono8",):
                a = np.frombuffer(msg.data, np.uint8)
                a = a.reshape(msg.height, msg.step)[:, :msg.width]
                bgr = cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
            else:
                return
            HUB.update(name, bgr, raw, enc, stamp)
        return cb


INDEX_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><title>hw_arm cameras</title>
<style>
 body{{background:#111;color:#ddd;font-family:system-ui,monospace;margin:0;padding:16px}}
 h1{{font-size:18px;font-weight:500;margin:0 0 12px}}
 .grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:14px}}
 .card{{background:#1b1b1b;border:1px solid #333;border-radius:8px;overflow:hidden}}
 .card h2{{font-size:13px;margin:0;padding:8px 10px;background:#222;color:#9fd}}
 .card img{{display:block;width:100%}}
 .meta{{font-size:11px;color:#888;padding:6px 10px;font-family:monospace}}
 a{{color:#6cf}}
</style></head><body>
<h1>hw_arm 相机（数据源：ROS 话题）</h1>
<div class="grid">
{cards}
</div>
<p class="meta">AI 取单帧： <code>/名字/snapshot.jpg</code> · <code>/名字/frame.png</code>
 · 深度原始：<code>/名字/raw.npy</code> · 统计：<code>/status.json</code></p>
</body></html>"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *a):    # 静音，别刷屏
        pass

    def _send(self, code: int, ctype: str, body: bytes, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if extra:
            for k, v in extra.items():
                self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0].strip("/")
        parts = [p for p in path.split("/") if p]

        if not parts:
            cards = []
            for n in HUB.names():
                d = HUB.get(n)
                sh = d.get("shape")
                dim = f"{sh[1]}x{sh[0]}" if sh else "?"
                cards.append(
                    f'<div class="card"><h2>{n}</h2>'
                    f'<img src="/{n}" alt="{n}">'
                    f'<div class="meta">{dim} · enc={d.get("enc","?")}'
                    f' · frames={HUB.counts.get(n,0)}</div></div>')
            if not cards:
                cards = ['<div class="card"><h2>还没有图像</h2>'
                         '<div class="meta">检查相机节点是否在跑</div></div>']
            body = INDEX_HTML.format(cards="\n".join(cards)).encode()
            return self._send(200, "text/html; charset=utf-8", body)

        if parts == ["status.json"]:
            out = {n: {"enc": HUB.get(n).get("enc"),
                       "frames": HUB.counts.get(n, 0),
                       "shape": (list(HUB.get(n).get("shape"))
                                 if HUB.get(n).get("shape") else None)}
                   for n in HUB.names()}
            return self._send(200, "application/json",
                              json.dumps(out).encode())

        name = parts[0]
        sub = parts[1] if len(parts) > 1 else ""

        if sub == "snapshot.jpg" or sub == "frame.jpg":
            d = HUB.get(name)
            if not d.get("jpeg"):
                return self._send(404, "text/plain", b"no frame yet")
            return self._send(200, "image/jpeg", d["jpeg"])

        if sub == "frame.png":
            d = HUB.get(name)
            if not d.get("png"):
                return self._send(404, "text/plain", b"no frame yet")
            return self._send(200, "image/png", d["png"])

        if sub == "raw.npy":
            d = HUB.get(name)
            if d.get("raw") is None:
                return self._send(404, "text/plain", b"no raw data")
            bio = io.BytesIO()
            np.save(bio, d["raw"])
            return self._send(200, "application/octet-stream", bio.getvalue())

        if sub in ("", "/"):
            # MJPEG 流
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    d = HUB.get(name)
                    buf = d.get("jpeg")
                    if buf:
                        self.wfile.write(b"--frame\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(b"Content-Length: " + str(len(buf)).encode() + b"\r\n\r\n")
                        self.wfile.write(buf)
                        self.wfile.write(b"\r\n")
                    time.sleep(1 / 15.0)
            except (BrokenPipeError, ConnectionResetError):
                return
            return

        return self._send(404, "text/plain", b"not found")


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", action="append", default=[],
                    metavar="NAME=ROS_TOPIC",
                    help="可重复。默认订阅 global / global_depth / wrist")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--depth-far", type=float, default=3.0,
                    help="深度伪彩归一化上限（米）")
    args = ap.parse_args()

    topics = []
    if args.topic:
        for t in args.topic:
            if "=" not in t:
                print(f"❌ --topic 要 NAME=话题，收到 {t!r}")
                return 2
            n, tp = t.split("=", 1)
            topics.append((n.strip(), tp.strip()))
    else:
        topics = list(DEFAULT_TOPICS)

    rclpy.init()
    node = ImageNode(topics, args.depth_far)

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()

    print()
    print(f"  ⭐ 网页看画面：  http://{args.host}:{args.port}/")
    for n, tp in topics:
        print(f"     http://{args.host}:{args.port}/{n:<14}  ({tp})")
    print(f"  ⭐ AI 取单帧：   curl -s http://{args.host}:{args.port}/<名字>/snapshot.jpg -o /tmp/x.jpg")
    print()
    print("  Ctrl-C 退出。\n")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
