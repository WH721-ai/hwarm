#!/usr/bin/env python3
"""抓一张图 / 列出相机 —— 全局相机 + 腕部 D435

═══════════════════════════════════════════════════════════════════════════
本机的相机（2026-12-06 实查）
═══════════════════════════════════════════════════════════════════════════
    by-id / 名称                          节点                          是谁
    usb-HSX-260720-J_Integrated_Camera    video1 (采集) video4 (元数据)  USB 相机
    usb-_Integrated_Camera_0001           video2 (采集) video3 (元数据)  内置相机
    usb-Intel_R__RealSense..._143623027264
        video8 → video9（彩色那一对）
        video6 → video7（红外/深度那一对）
        video0 → video5（深度 Z16）
        + video6/7/8/9 都在它下面

  ⚠️ 设备号会变（插拔顺序、多个 UVC 设备），所以本脚本优先按 **by-id** 找。

═══════════════════════════════════════════════════════════════════════════
⚠️ 独占性：一台相机同时只能被一个进程打开
═══════════════════════════════════════════════════════════════════════════
实测踩过的坑：
    realsense-viewer  独占整个 D435（video0/6/7/8/9），此时 OpenCV 打不开
    camera_gui.py     独占 /dev/video1
报错长这样：
    VIDIOC_REQBUFS returned -1 (Device or resource busy)
    OpenCV: 打不开

→ 抓 D435 之前先关掉 realsense-viewer；抓全局相机前先关掉占用它的程序。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    python3 $HW_ARM_SCRIPTS/cam_capture.py --list          # 只看有哪些相机
    python3 $HW_ARM_SCRIPTS/cam_capture.py --cam global    # 抓全局相机
    python3 $HW_ARM_SCRIPTS/cam_capture.py --cam wrist     # 抓 D435 彩色
    python3 $HW_ARM_SCRIPTS/cam_capture.py --cam all       # 两个都抓
    python3 $HW_ARM_SCRIPTS/cam_capture.py --cam global --out /tmp/g.png
    python3 $HW_ARM_SCRIPTS/cam_capture.py --cam global --size 1920x1080

⚠️ D435 彩色优先用 pyrealsense2；没装就退回 V4L2（见 --list 的输出）。
   装 pyrealsense2：
       pip3 install --break-system-packages pyrealsense2
"""

from __future__ import annotations

import argparse
import glob
import os
import sys

import numpy as np

try:
    import cv2
except ImportError:
    print("❌ 找不到 cv2（sudo apt install python3-opencv）")
    sys.exit(2)


# 已知相机：逻辑名 -> by-id 前缀（按优先级）
CAMERA_BY_ID = {
    "global": [
        "usb-HSX-260720-J_Integrated_Camera-video-index0",
        "usb-_Integrated_Camera_0001-video-index0",
    ],
    "wrist": [
        # D435 的彩色节点（index0 是它下面第一对）
        "usb-Intel_R__RealSense_TM__Depth_Camera_435",
    ],
}

BY_ID_DIR = "/dev/v4l/by-id"


def _resolve_by_id(prefix: str) -> str | None:
    if not os.path.isdir(BY_ID_DIR):
        return None
    for p in sorted(glob.glob(os.path.join(BY_ID_DIR, "*"))):
        name = os.path.basename(p)
        if name.startswith(prefix) and name.endswith("-video-index0"):
            real = os.path.realpath(p)
            if os.path.exists(real):
                return real
    return None


def _sysfs_name(idx: int) -> str:
    f = f"/sys/class/video4linux/video{idx}/name"
    try:
        with open(f, encoding="utf-8") as fh:
            return fh.read().strip()
    except OSError:
        return "?"


def list_devices() -> None:
    print("  /dev/video* 一览")
    print(f"  {'节点':<16}{'名字':<40}{'占用'}")
    for path in sorted(glob.glob("/dev/video*"),
                       key=lambda p: int(p.replace("/dev/video", ""))):
        idx = int(path.replace("/dev/video", ""))
        users = []
        for fd in glob.glob("/proc/[0-9]*/fd/*"):
            try:
                if os.readlink(fd) == path:
                    users.append(fd.split("/")[2])
            except OSError:
                continue
        cmds = []
        for pid in sorted(set(users)):
            try:
                with open(f"/proc/{pid}/comm", encoding="utf-8") as fh:
                    cmds.append(f"{pid}:{fh.read().strip()}")
            except OSError:
                cmds.append(pid)
        tag = ("  ⚠️ " + ", ".join(cmds)) if cmds else "  — 空闲"
        print(f"  {path:<16}{_sysfs_name(idx):<40}{tag}")

    print("\n  按 by-id 解析：")
    for role, prefixes in CAMERA_BY_ID.items():
        got = None
        for pre in prefixes:
            got = _resolve_by_id(pre)
            if got:
                break
        print(f"    {role:<8}-> {got or '❌ 没找到'}")

    try:
        import pyrealsense2  # noqa: F401
        print("\n  pyrealsense2: ✅ 已装（D435 走原生 API）")
    except ImportError:
        print("\n  pyrealsense2: ❌ 没装（D435 只能试 V4L2，可能取不到彩色）")


def grab_v4l2(dev: str, size: tuple[int, int] | None,
              warmup: int = 5) -> np.ndarray | None:
    """用 OpenCV/V4L2 抓一帧。失败返回 None。"""
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    if size:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    # UVC 相机前几帧常常是空的，多读几次
    frame = None
    for _ in range(warmup):
        ok, f = cap.read()
        if ok and f is not None and f.size > 0:
            frame = f
            break
    cap.release()
    return frame


def grab_realsense(size: tuple[int, int] | None) -> np.ndarray | None:
    """用 pyrealsense2 抓 D435 彩色一帧。没装或失败返回 None。"""
    try:
        import pyrealsense2 as rs
    except ImportError:
        return None
    w, h = size if size else (640, 480)
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, 30)
    try:
        pipe.start(cfg)
        for _ in range(30):        # 等自动曝光稳定
            frames = pipe.wait_for_frames(timeout_ms=3000)
            c = frames.get_color_frame()
            if c:
                img = np.asanyarray(c.get_data())
        pipe.stop()
        return img if 'img' in dir() else None
    except Exception as e:          # noqa: BLE001
        print(f"    pyrealsense2 失败: {e}")
        try:
            pipe.stop()
        except Exception:           # noqa: BLE001
            pass
        return None


def save(img: np.ndarray, out: str, tag: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out)) or ".", exist_ok=True)
    ok = cv2.imwrite(out, img)
    h, w = img.shape[:2]
    print(f"    ✅ {tag}: {w}x{h}  mean={img.mean():.1f}  -> {out}"
          if ok else f"    ❌ 写文件失败: {out}")


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="只列出相机，不抓图")
    ap.add_argument("--cam", default="global",
                    choices=["global", "wrist", "all"], help="抓哪个")
    ap.add_argument("--out", default="", help="输出路径（--cam all 时按后缀区分）")
    ap.add_argument("--size", default="", help='分辨率，如 1280x720；留空用默认')
    ap.add_argument("--device", default="",
                    help="强制指定 /dev/videoN（覆盖 by-id 探测）")
    args = ap.parse_args()

    if args.list:
        list_devices()
        return 0

    size = None
    if args.size:
        w, h = args.size.lower().split("x")
        size = (int(w), int(h))

    targets = ["global", "wrist"] if args.cam == "all" else [args.cam]
    rc = 0
    for role in targets:
        print(f"  ── {role} ──")
        img = None

        if role == "wrist":
            img = grab_realsense(size)
            if img is None:
                dev = args.device or None
                if dev is None:
                    for p in sorted(glob.glob(os.path.join(
                            BY_ID_DIR, "*RealSense*video-index0"))):
                        dev = os.path.realpath(p)
                        break
                if dev:
                    print(f"    V4L2 回退: {dev}")
                    img = grab_v4l2(dev, size)
                else:
                    print("    ❌ 找不到 D435 节点")
        else:
            dev = args.device or None
            if dev is None:
                for pre in CAMERA_BY_ID["global"]:
                    dev = _resolve_by_id(pre)
                    if dev:
                        break
            if dev:
                print(f"    设备: {dev}  ({_sysfs_name(int(dev.replace('/dev/video','')))})")
                img = grab_v4l2(dev, size)
            else:
                print("    ❌ 找不到全局相机")

        if img is None:
            print("    ❌ 抓不到帧")
            print("       常见原因：被别的进程独占（realsense-viewer / camera_gui.py）")
            print("       先 --list 看「占用」那列，关掉占用的程序再试")
            rc = 1
            continue

        if args.out:
            if args.cam == "all":
                base, ext = os.path.splitext(args.out)
                out = f"{base}_{role}{ext or '.png'}"
            else:
                out = args.out
        else:
            out = f"/tmp/cam_{role}.png"
        save(img, out, role)

    return rc


if __name__ == "__main__":
    sys.exit(main())
