#!/usr/bin/env python3
"""D435 自检：USB 带宽、流是否真的在出数据、内参是否合理。

这个脚本**只读**，不碰机械臂、不碰 CAN。

用法：
    ros2 run hw_arm_vision check_camera.py
    ros2 run hw_arm_vision check_camera.py --rate-window 5 --expect-fps 25

它检查四件事：
    1. 相机是否被 libusb / RealSense SDK 枚举到（含固件版本）
    2. USB 链路的协商速度 —— **这是 D435 最常见的问题来源**
    3. 关键话题是否真的有数据、帧率够不够
    4. CameraInfo 里的内参是否被填过（fx/fy 为 0 说明是空壳）

退出码：0 全通过；1 有失败项。
"""

import argparse
import os
import subprocess
import sys
import time


def _run(cmd, timeout=10, want_partial=False, env=None):
    """跑子进程。

    ⚠️ `ros2 topic hz` 是**一直跑**的，只能靠 timeout 打断；
       而 subprocess.run 超时会抛 TimeoutExpired，**输出在异常对象里**，
       不在返回值里。早先的版本直接 return str(e)，于是永远判成"没有数据"。
       这里把 e.stdout/e.stderr 取出来。
    """
    try:
        r = subprocess.run(cmd, capture_output=True, text=True,
                           timeout=timeout, env=env)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired as e:
        out = ""
        for blob in (e.stdout, e.stderr):
            if blob:
                out += blob.decode() if isinstance(blob, bytes) else blob
        if want_partial and out:
            return 0, out
        return 1, out or f"超时且无输出（{timeout}s）"
    except Exception as e:                                   # noqa: BLE001
        return 1, str(e)


def check_device():
    """用 rs-enumerate-devices 看设备与固件。"""
    code, out = _run(["rs-enumerate-devices", "-s"], timeout=20)
    if code != 0 or "RealSense" not in out:
        return False, f"SDK 枚举不到设备：{out.strip()[:200]}"
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    return True, " | ".join(lines[:4])


def check_usb():
    """查 USB 协商速度。D435 必须 3.x（5000 Mbps 或 10000）。"""
    code, out = _run(["lsusb", "-d", "8086:", "-v"], timeout=10)
    # 更可靠的是 sysfs：找 8086:0b07 对应的 speed
    code2, ls = _run(["lsusb"], timeout=10)
    has = "8086:0b07" in ls
    if not has:
        return False, "lsusb 里没有 8086:0b07（相机没插好或不是 D435）"

    # 从 sysfs 读速度
    speed = None
    try:
        import glob
        for d in glob.glob("/sys/bus/usb/devices/*/"):
            try:
                vid = open(d + "idVendor").read().strip()
                pid = open(d + "idProduct").read().strip()
            except OSError:
                continue
            if (vid, pid) == ("8086", "0b07"):
                speed = float(open(d + "speed").read().strip())
                break
    except Exception:                                        # noqa: BLE001
        pass

    if speed is None:
        return False, "lsusb 看得到，但 sysfs 读不到 speed（可能刚枚举）"
    if speed >= 5000:
        return True, f"USB {speed:.0f} Mbps（3.x，带宽充足）"
    return False, (f"USB {speed:.0f} Mbps（**2.x，带宽不足**）—— "
                   f"color 与点云多半出不来，请换到蓝色 USB3 口")


def check_topic(topic, expect_fps, window):
    """用 ros2 topic hz 采样一段时间，取平均帧率。"""
    # ⚠️ 必须关掉子进程的 stdout 缓冲：`ros2 topic hz` 会一直跑，
    #    我们靠 timeout 打断它；若不缓冲，管道里可能一个字都没刷出来就没了。
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    code, out = _run(["ros2", "topic", "hz", topic],
                     timeout=window + 3, want_partial=True, env=env)
    for line in out.splitlines():
        if "average rate" in line:
            try:
                rate = float(line.split("average rate:")[1].split()[0])
            except (IndexError, ValueError):
                continue
            ok = rate >= expect_fps * 0.7
            return ok, f"{rate:.1f} Hz（期望 ≈{expect_fps}）"
    return False, "**没有数据**"


def check_camera_info(topic):
    """内参被填过就说明标定信息有效（fx/fy 非零）。"""
    code, out = _run(["ros2", "topic", "echo", "--once",
                      "--field", "k", topic], timeout=15)
    if code != 0:
        return False, "读不到 CameraInfo"
    try:
        nums = [float(x) for x in out.replace("[", " ").replace("]", " ")
                .replace(",", " ").split()]
    except ValueError:
        return False, f"解析失败：{out.strip()[:120]}"
    if len(nums) < 9:
        return False, f"k 数组长度 {len(nums)}，不足 9"
    fx, fy, cx, cy = nums[0], nums[4], nums[2], nums[5]
    if fx <= 0 or fy <= 0:
        return False, f"内参无效 fx={fx} fy={fy}"
    return True, f"fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}"


def main():
    ap = argparse.ArgumentParser(description="D435 自检（只读）")
    ap.add_argument("--namespace", default="", help="话题前缀，如 /camera/d435")
    ap.add_argument("--expect-fps", type=float, default=25.0)
    ap.add_argument("--rate-window", type=float, default=6.0)
    args = ap.parse_args()

    ns = args.namespace.rstrip("/")
    results = []

    ok, msg = check_device()
    results.append(("① 设备枚举", ok, msg))

    ok, msg = check_usb()
    results.append(("② USB 带宽", ok, msg))

    if not results[0][1]:
        _print(results)
        print("\n⚠️ 设备都没枚举到，后面的话题检查跳过。")
        return 1

    topics = [
        ("③ 深度图", f"{ns}/depth/image_rect_raw", args.expect_fps),
        ("④ 彩色图", f"{ns}/color/image_raw", args.expect_fps),
        ("⑤ 对齐深度", f"{ns}/aligned_depth_to_color/image_raw", args.expect_fps),
        ("⑥ 点云", f"{ns}/depth/color/points", args.expect_fps),
    ]
    for label, topic, fps in topics:
        ok, msg = check_topic(topic, fps, args.rate_window)
        results.append((f"{label} {topic}", ok, msg))

    ok, msg = check_camera_info(f"{ns}/color/camera_info")
    results.append(("⑦ 彩色内参", ok, msg))

    _print(results)
    bad = [r for r in results if not r[1]]
    if bad:
        print(f"\n❌ {len(bad)} 项未通过。")
        print("   最常见原因：① 相机插在 USB 2.x 口 ② URDF 没 include 相机 ③ 驱动没起")
        return 1
    print("\n✅ 全部通过。")
    return 0


def _print(results):
    print()
    for name, ok, msg in results:
        mark = "✅" if ok else "❌"
        print(f"  {mark} {name}")
        print(f"       {msg}")
    print()


if __name__ == "__main__":
    sys.exit(main())
