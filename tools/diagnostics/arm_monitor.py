#!/usr/bin/env python3
"""全程监听机械臂控制链的所有数据源 —— 用来定位"一顿一顿"的根因

════════════════════════════════════════════════════════════════════════════
它解决什么问题
════════════════════════════════════════════════════════════════════════════
已经试过三种命令生成方式（100 Hz 流式 / 250 Hz 流式 / JTC 样条），
**都还顿**。说明问题不在"命令怎么生成"，而在**更下游**。

这个脚本同时记录控制链上**每一层**的数据，事后就能回答：

    JTC 的参考轨迹是平滑的吗？
        ├─ 不平滑  -> 问题在 JTC/参数
        └─ 平滑    -> 往下一层看
              ↓
    硬件收到的命令（dynamic_joint_states 里的 command interface）平滑吗？
        ├─ 不平滑  -> 问题在 controller_manager 的更新节奏
        └─ 平滑    -> 往下一层看
              ↓
    电机实际位置/速度平滑吗？
        ├─ 不平滑  -> **问题在 CAN / 电机内部**（最可能）
        └─ 平滑    -> 那就不是控制链，是机械/摩擦

════════════════════════════════════════════════════════════════════════════
监听的数据源
════════════════════════════════════════════════════════════════════════════
    /joint_states                          实测 q / dq / tau（125 Hz）
    /hw_arm_controller/controller_state     JTC 的**参考轨迹** + 反馈 + 误差
    /dynamic_joint_states                   硬件层命令接口(含 velocity) + 状态接口
                                            （这是"硬件到底收到什么"的唯一直接证据）
    can0 统计（ip -s link）                  每 2 秒采一次，看 error/dropped 增量

⚠️ 有些话题可能不存在（取决于配置），脚本会提示，不会报错退出。

════════════════════════════════════════════════════════════════════════════
用法
════════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # ① 机械臂已启动（arm_up.sh），这个脚本只管听，不动臂
    python3 $HW_ARM_DIAGNOSTICS/arm_monitor.py

    # ② 另开终端用 cartesian_pose_tool.py 走几段运动
    # ③ 回来 Ctrl-C 停监听

    # ④ 分析
    python3 $HW_ARM_DIAGNOSTICS/arm_monitor.py --analyze /tmp/arm_monitor_xxx.csv
"""

from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
import threading
import time

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
except ImportError:
    print("❌ 找不到 rclpy —— 先 source env.sh")
    sys.exit(2)

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
WS = os.environ.get("HW_ARM_WS", os.path.expanduser("~/hw_arm/hw_arm_ws"))


# ═════════════════════════════════════════════════════════════════════════════
# 记录器：回调只 append，落盘在独立线程
# ═════════════════════════════════════════════════════════════════════════════
class Recorder:
    def __init__(self, path):
        self.path = path
        self.buf = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.n = 0
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def push(self, row):
        with self.lock:
            self.buf.append(row)
            self.n += 1

    def _run(self):
        new = not os.path.exists(self.path)
        with open(self.path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["t_recv", "t_stamp", "kind"] + [f"v{i}" for i in range(1, 25)])
            while not self.stop.is_set():
                time.sleep(0.5)
                with self.lock:
                    items, self.buf = self.buf, []
                for r in items:
                    w.writerow(r)
                f.flush()

    def close(self):
        self.stop.set()
        self.t.join(timeout=3.0)
        with self.lock:
            items, self.buf = self.buf, []
        if items:
            with open(self.path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                for r in items:
                    w.writerow(r)
        return self.n


def pad(v, n=24):
    v = [float(x) for x in v][:n]
    return v + [""] * (n - len(v))


# ═════════════════════════════════════════════════════════════════════════════
# 订阅节点
# ═════════════════════════════════════════════════════════════════════════════
class Monitor(Node):
    def __init__(self, rec):
        super().__init__("arm_monitor")
        self.rec = rec
        self.seen = {}
        self._stop = threading.Event()
        self._spin = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin.start()

    def _spin_loop(self):
        while not self._stop.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.002)
            except Exception:      # noqa: BLE001
                return

    def stop_spin(self):
        self._stop.set()
        self._spin.join(timeout=1.0)

    def _stamp(self, msg):
        h = getattr(msg, "header", None)
        if h is None:
            return 0.0
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def _put(self, kind, order, msg):
        idx = {n: i for i, n in enumerate(order)}
        if not all(j in idx for j in JOINTS):
            return
        st = self._stamp(msg)
        self.seen[kind] = self.seen.get(kind, 0) + 1
        return st, idx

    # ── /joint_states ────────────────────────────────────────────────────────
    def cb_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        q = [msg.position[idx[j]] for j in JOINTS]
        dq = ([msg.velocity[idx[j]] for j in JOINTS]
              if len(msg.velocity) == len(msg.name) else [0.0] * 6)
        tau = ([msg.effort[idx[j]] for j in JOINTS]
               if len(msg.effort) == len(msg.name) else [0.0] * 6)
        self.seen["js"] = self.seen.get("js", 0) + 1
        self.rec.push([f"{time.monotonic():.6f}", f"{self._stamp(msg):.9f}",
                       "js"] + pad(q + dq + tau))

    # ── JTC controller_state（参考轨迹 + 反馈 + 误差）────────────────────────
    def cb_cs(self, msg):
        try:
            order = list(msg.joint_names)
        except AttributeError:
            return
        idx = {n: i for i, n in enumerate(order)}
        if not all(j in idx for j in JOINTS):
            return
        ref_p = list(msg.reference.positions)
        ref_v = list(msg.reference.velocities)
        fb_p = list(msg.feedback.positions)
        fb_v = list(msg.feedback.velocities)
        er_p = list(msg.error.positions)

        def take(v):
            return [v[idx[j]] if idx[j] < len(v) else 0.0 for j in JOINTS]

        self.seen["cs"] = self.seen.get("cs", 0) + 1
        self.rec.push([f"{time.monotonic():.6f}", f"{self._stamp(msg):.9f}",
                       "cs"] + pad(take(ref_p) + take(ref_v) + take(er_p)
                                   + take(fb_p) + take(fb_v)))

    # ── /dynamic_joint_states（硬件层接口）──────────────────────────────────
    def cb_djs(self, msg):
        try:
            names = [j.name for j in msg.joint_names]
            vals = [s.value for s in msg.interface_values]
        except AttributeError:
            return
        if not names:
            return
        row = {}
        for n, v in zip(names, vals):
            if isinstance(v, (list, tuple)):
                continue
            row[n] = float(v)
        pick = []
        for j in JOINTS:
            for iface in ("position", "velocity", "effort", "gravity_torque"):
                key = f"{j}/{iface}"
                if key in row:
                    pick.append(row[key])
        if not pick:
            return
        self.seen["djs"] = self.seen.get("djs", 0) + 1
        self.rec.push([f"{time.monotonic():.6f}", f"{self._stamp(msg):.9f}",
                       "djs"] + pad(pick))


# ═════════════════════════════════════════════════════════════════════════════
# CAN 统计
# ═════════════════════════════════════════════════════════════════════════════
def can_stats(iface="can0"):
    try:
        out = subprocess.run(["ip", "-s", "link", "show", iface],
                             capture_output=True, text=True, timeout=2.0)
        return out.stdout
    except Exception:      # noqa: BLE001
        return ""


def can_watch(rec, stop, period=2.0, iface="can0"):
    while not stop.is_set():
        txt = can_stats(iface)
        if txt:
            # ip -s link 是多行文本，CSV 放不下 -> 写旁路文件
            with open(os.path.join(os.path.dirname(rec.path), "can_samples.txt"),
                      "a", encoding="utf-8") as f:
                f.write(f"=== {time.strftime('%H:%M:%S')} ===\n{txt}\n")
        stop.wait(period)


# ═════════════════════════════════════════════════════════════════════════════
# 分析
# ═════════════════════════════════════════════════════════════════════════════
def analyze(path):
    if not os.path.isfile(path):
        print(f"  ❌ 日志不存在: {path}")
        return
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    data = {}
    for r in rows:
        data.setdefault(r["kind"], []).append(r)
    if not data:
        print("  日志是空的")
        return

    print()
    print("=" * 78)
    print(f"  全链路分析  {path}")
    print("=" * 78)

    # ① 每个话题的到达节奏
    print("\n  ① 到达节奏（抖动 = 控制链的定时质量）")
    print(f"     {'来源':<20}{'样本':>7}{'中位间隔':>11}{'p1/p99':>18}{'最大':>10}{'std':>10}")
    for kind, name in (("js", "/joint_states"), ("cs", "JTC controller_state"),
                       ("djs", "dynamic_joint_states")):
        rs = data.get(kind, [])
        if len(rs) < 10:
            print(f"     {name:<20}{len(rs):>7}   （不够/不存在）")
            continue
        t = np.array([float(r["t_recv"]) for r in rs])
        dt = np.diff(t) * 1000.0
        good = dt[(dt > 0) & (dt < 500)]
        if good.size == 0:
            continue
        print(f"     {name:<20}{len(rs):>7}{np.median(good):>10.2f}ms"
              f"{np.percentile(good,1):>8.2f}/{np.percentile(good,99):<8.2f}"
              f"{good.max():>9.2f}ms{good.std():>9.3f}ms")

    def series(kind, col):
        rs = data.get(kind, [])
        if not rs:
            return None, None
        t = np.array([float(r["t_recv"]) for r in rs])
        v = np.array([float(r.get(f"v{col}") or "nan") for r in rs])
        m = np.isfinite(v)
        return t[m], v[m]

    # ② JTC 的参考轨迹平滑吗
    print("\n  ② JTC 的参考轨迹（v3 = reference position，joint3）")
    t_ref, p_ref = series("cs", 3)
    if t_ref is not None and len(t_ref) > 50:
        vel = np.gradient(p_ref, t_ref)
        acc = np.gradient(vel, t_ref)
        mv = np.abs(vel) > np.radians(0.5)
        print(f"     运动样本 {mv.sum()}/{len(t_ref)}")
        if mv.sum() > 10:
            print(f"     速度 峰值 {np.degrees(np.max(np.abs(vel))):.2f} °/s   "
                  f"加速度峰值 {np.degrees(np.max(np.abs(acc))):.1f} °/s²")
            print(f"     速度的包络是否单峰（前/后半程对比）："
                  f"{np.degrees(np.max(np.abs(vel[:len(vel)//2]))):.1f} / "
                  f"{np.degrees(np.max(np.abs(vel[len(vel)//2:]))):.1f} °/s")
    else:
        print("     （没有 controller_state 数据 —— JTC 没发布，或话题名不同）")

    # ③ 参考 vs 实测：谁在顿
    print("\n  ③ 参考轨迹 vs 实测位置（joint3）—— —— 判断「顿」发生在哪一层")
    t_q, p_q = series("js", 3)
    if t_ref is not None and t_q is not None and len(t_ref) > 50 and len(t_q) > 50:
        # 把参考按时间插到实测的时刻上
        ref_on_q = np.interp(t_q, t_ref, p_ref)
        err = p_q - ref_on_q
        m = (t_q > t_q.min() + 0.5)
        if m.sum() > 20:
            print(f"     跟踪误差 |q − ref|: 中位 {np.degrees(np.median(np.abs(err[m]))):.3f}°"
                  f"  最大 {np.degrees(np.max(np.abs(err[m]))):.3f}°")
        # 比较"二阶差分"的粗糙度：参考 vs 实测
        d2_ref = np.diff(np.interp(t_q, t_ref, p_ref), n=2)
        d2_q = np.diff(p_q, n=2)
        print(f"     二阶差分(std): 参考 {np.degrees(np.std(d2_ref))*1000:.2f} mdeg"
              f"   实测 {np.degrees(np.std(d2_q))*1000:.2f} mdeg")
        print(f"     -> 说明：实测 = {np.degrees(np.std(d2_q))/max(1e-9,np.degrees(np.std(d2_ref))):.1f}"
              f" 倍于参考。若远大于 1，粗糙度是**下游**(CAN/电机)引入的。")

    # ④ 频谱：找周期性
    print("\n  ④ 实测 joint3 速度的频谱（找「顿」的频率）")
    if t_q is not None and len(t_q) > 200:
        dtm = float(np.median(np.diff(t_q)))
        fs = 1.0 / dtm
        # 只看运动段
        vel = np.gradient(p_q, t_q)
        mv = np.abs(vel) > np.radians(1.0)
        if mv.sum() > 128:
            idx = np.where(mv)[0]
            i0, i1 = idx[0], idx[-1]
            seg = p_q[i0:i1 + 1] - np.polyval(np.polyfit(np.arange(i1 - i0 + 1),
                                                         p_q[i0:i1 + 1], 1),
                                              np.arange(i1 - i0 + 1))
            if len(seg) > 64:
                F = np.abs(np.fft.rfft(seg * np.hanning(len(seg))))
                fr = np.fft.rfftfreq(len(seg), dtm)
                k = np.argsort(F[3:])[::-1][:5] + 3
                print(f"     采样 {fs:.1f} Hz，取运动段 {len(seg)} 点")
                print("     主要频率: " + ", ".join(f"{fr[i]:.2f} Hz" for i in k))
                print("     ⚠️ 注意编码器量化 0.0218°，低速时这些峰可能是量化假象")
        else:
            print("     （运动样本不足）")

    # ⑤ CAN
    print("\n  ⑤ CAN 统计")
    candir = os.path.dirname(path)
    cpath = os.path.join(candir, "can_samples.txt")
    if os.path.isfile(cpath):
        txt = open(cpath, encoding="utf-8").read()
        import re
        rx = re.findall(r"RX:\s+bytes\s+packets\s+errors\s+dropped\s+missed\s+mcast\s*\n\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)", txt)
        tx = re.findall(r"TX:\s+bytes\s+packets\s+errors\s+dropped\s+carrier\s+collisions\s*\n\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)", txt)
        if rx:
            a = np.array(rx, dtype=float)
            print(f"     RX 采样 {len(a)} 次: packets {int(a[0,1])} -> {int(a[-1,1])}"
                  f"  errors 增量 {int(a[-1,2]-a[0,2])}  dropped 增量 {int(a[-1,3]-a[0,3])}")
        else:
            print("     （can_samples.txt 里没解析出 RX 行，看原文件）")
        if tx:
            a = np.array(tx, dtype=float)
            print(f"     TX: packets {int(a[0,1])} -> {int(a[-1,1])}"
                  f"  errors 增量 {int(a[-1,2]-a[0,2])}")
    else:
        print("     （没有 CAN 采样文件）")
    print()


# ═════════════════════════════════════════════════════════════════════════════
def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--analyze", default="", help="只分析已有日志")
    ap.add_argument("--out", default="", help="日志路径（默认 /tmp/arm_monitor_<时间>.csv）")
    ap.add_argument("--can-iface", default="can0")
    ap.add_argument("--can-period", type=float, default=2.0)
    args = ap.parse_args()

    if args.analyze:
        analyze(args.analyze)
        return 0

    path = args.out or time.strftime("/tmp/arm_monitor_%Y%m%d_%H%M%S.csv")
    rec = Recorder(path)
    print(f"  日志: {path}")

    rclpy.init()
    node = Monitor(rec)
    try:
        from control_msgs.msg import (JointTrajectoryControllerState,
                                      DynamicJointState)
        node.create_subscription(JointState, "/joint_states", node.cb_js, 200)
        node.create_subscription(JointTrajectoryControllerState,
                                 "/hw_arm_controller/controller_state",
                                 node.cb_cs, 200)
        node.create_subscription(DynamicJointState, "/dynamic_joint_states",
                                 node.cb_djs, 200)
    except ImportError as e:
        print(f"  ⚠️ 缺 control_msgs：{e} —— 只监听 /joint_states")

    stop = threading.Event()
    th = threading.Thread(target=can_watch, args=(rec, stop, args.can_period,
                                                  args.can_iface), daemon=True)
    th.start()

    print()
    print("  ⭐ 正在监听。现在去另一个终端跑 cartesian_pose_tool.py 走几段运动。")
    print("  ⭐ 走完回来按 Ctrl-C。")
    print()
    try:
        while True:
            time.sleep(1.0)
            s = node.seen
            if s:
                print(f"     js={s.get('js',0):>6}  cs={s.get('cs',0):>6}  "
                      f"djs={s.get('djs',0):>6}", end="\r")
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        node.stop_spin()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        n = rec.close()
        print()
        print(f"  已写 {n} 行 -> {path}")
        print(f"  分析: python3 {os.path.basename(__file__)} --analyze {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
