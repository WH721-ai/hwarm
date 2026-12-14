"""位姿日志的离线跟踪误差与收包间隔分析。"""
import csv

import numpy as np


def analyze(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    if not rows:
        print("  日志是空的")
        return
    t = np.array([float(r["t_recv"]) for r in rows])
    ts = np.array([float(r["t_stamp"]) for r in rows])
    Q = np.array([[float(r[f"q{i}"]) for i in range(1, 7)] for r in rows])
    QC = np.array([[float(r[f"qc{i}"]) for i in range(1, 7)] for r in rows])

    print()
    print("=" * 74)
    print(f"  日志分析  {path}")
    print("=" * 74)
    print(f"  样本数 {len(rows)}   时长 {t[-1]-t[0]:.2f} s")
    print()

    # ── 实时性 ──
    dt = np.diff(t)
    good = dt[(dt > 0) & (dt < 1.0)]
    print("  ① 接收间隔（控制/通信实时性）")
    if good.size:
        fps = 1.0 / np.median(good)
        print(f"     中位间隔 {np.median(good)*1000:.2f} ms  -> 约 {fps:.1f} Hz")
        print(f"     p1/p99    {np.percentile(good,1)*1000:.2f} / {np.percentile(good,99)*1000:.2f} ms")
        print(f"     最大间隔  {good.max()*1000:.2f} ms")
        print(f"     抖动(std) {good.std()*1000:.3f} ms")
        over = np.sum(good > 0.010)
        print(f"     >10 ms 的间隔 {over} 个 ({100*over/good.size:.2f}%)")
    # 时间戳与接收时间的偏差（ros 时钟 vs 墙钟，看有没有系统性延迟）
    if np.all(ts > 0):
        lag = (t - t[0]) - (ts - ts[0])
        print(f"     时间戳-接收 偏差: 中位 {np.median(lag)*1000:+.2f} ms  "
              f"范围 [{lag.min()*1000:+.1f}, {lag.max()*1000:+.1f}] ms")
    print()

    # ── 跟随误差 ──
    err = QC - Q
    # 运动中的判据：实测 q 在变，或者命令和实测还有差距。
    # 只看 qc 的变化会漏掉"命令已到位、实际还在追"的那一段。
    dq_act = np.max(np.abs(np.diff(Q, axis=0, prepend=Q[:1])), axis=1)
    gap = np.max(np.abs(err), axis=1)
    moving = (dq_act > 1e-5) | (gap > np.radians(0.2))
    print("  ② 跟随误差（q_cmd − q_actual）")
    if moving.sum() > 5:
        e = err[moving]
        print(f"     运动中样本 {moving.sum()}")
        for j in range(6):
            print(f"     joint{j+1}: 中位 {np.degrees(np.median(e[:,j])):+.3f}°  "
                  f"最大 {np.degrees(np.max(np.abs(e[:,j]))):.3f}°")
        print(f"     全轴最大 {np.degrees(np.max(np.abs(e))):.3f}°")
    else:
        print("     （没有检测到运动）")
    print()

    # ── 稳态 ──
    print("  ③ 稳态（最后 1 秒）")
    tail = (t > t[-1] - 1.0) & (np.max(np.abs(np.diff(Q, axis=0, prepend=Q[:1])), axis=1) < 1e-4)
    if tail.sum() > 3:
        print(f"     稳态样本 {tail.sum()}   q 的 std = "
              f"{np.degrees(np.std(Q[tail], axis=0)).round(4)} °")
    else:
        print("     （末尾不够稳定）")
    print()
    print("  ⭐ 末端精度需要目标位姿才能算 —— 交互过程中每次到位都打印过了。")
    print()
