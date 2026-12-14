"""Offline comparison of J3 feedback torque on matched, moving portions of single-axis sweeps."""
import csv
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class Window:
    goal: int
    direction: int
    angles: np.ndarray  # joint coordinates, degrees
    speed: float        # absolute measured J3 speed, deg/s
    torque: float       # joint-space feedback, N m
    residual: float     # feedback minus the driver's gravity + trim


def read_pose(path):
    fields = ["t_stamp", *[f"q{i}" for i in range(1, 7)], "tau3",
              *[f"qc{i}" for i in range(1, 7)]]
    with open(path, encoding="utf-8") as f:
        rows = csv.DictReader(f)
        if not set(fields).issubset(rows.fieldnames or []):
            raise ValueError("CSV 缺少关节时间、位置、目标或 tau3 列")
        data = np.array([[float(row[key]) for key in fields] for row in rows])
    if len(data) < 15 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("CSV 太短、含非有限值或时间戳不递增；请每轮单独记录")
    return data[:, 0], np.degrees(data[:, 1:7]), data[:, 7], np.degrees(data[:, 8:])


def read_driver(path):
    text = Path(path).read_text(encoding="utf-8", errors="replace")
    if "J3 起动补偿: 关闭" not in text or "J3 起动补偿: 开启" in text:
        raise ValueError("请使用起动补偿关闭的单次启动日志")
    if "dry_run=false" not in text or "重力补偿: 开" not in text or "Command interfaces are [position velocity]" not in text:
        raise ValueError("测量需要位置和速度轨迹控制、开启重力补偿的真机日志")
    diag = []
    goals = []
    start = None
    for line in text.splitlines():
        stamp = re.search(r"\[(\d+\.\d+)\]", line)
        if not stamp:
            continue
        time = float(stamp[1])
        if "[摩擦诊断] J3 " in line:
            values = dict(re.findall(r"(\w+)=([+-]?[\d.]+)", line))
            diag.append([time, *[float(values[k]) for k in
                                  ("q", "vel_cmd", "slide", "extra", "ff_ok", "tau_cmd_joint")]])
        elif "Accepted new action goal" in line:
            start = time
        elif "Goal reached, success!" in line and start is not None:
            goals.append((start, time))
            start = None
        elif "Aborted" in line or "Canceled" in line:
            start = None
    diag = np.array(diag)
    if not goals or len(diag) < 2 or not np.isfinite(diag).all() or np.any(np.diff(diag[:, 0]) <= 0):
        raise ValueError("缺少成功轨迹或连续摩擦诊断；请开启 friction_debug")
    return goals, diag


def sliding_windows(pose_path, driver_path):
    t, q, tau, target = read_pose(pose_path)
    goals, diag = read_driver(driver_path)
    windows = []
    used_goals = 0
    for n, (start, end) in enumerate(goals, 1):
        # qc is the accepted endpoint, not the instantaneous reference.
        a, b = t.searchsorted([start - 0.05, start + 0.1])
        if (a == 0 or b >= len(t) or end > t[-1] or end <= start
                or abs(start - t[a]) > 0.1 or abs(start - t[b]) > 0.15):
            continue
        delta = target[b] - target[a]
        if abs(delta[2]) < 0.5 or np.max(np.abs(np.delete(delta, 2))) > 0.02:
            continue
        direction = int(np.sign(delta[2]))
        used_goals += 1
        i, stop = t.searchsorted([start + 0.15 * (end-start), end - 0.15 * (end-start)])
        while i < stop:
            # Two adjacent 48 ms halves. Reject stops, reversals and rapidly
            # changing speed; accepted windows never reuse feedback samples.
            mid, j = t.searchsorted([t[i] + 0.0475, t[i] + 0.0955])
            if j >= stop:
                break
            span = slice(i, j+1)
            dt = np.diff(t[span])
            if mid >= j or max(dt) > 0.020 or np.any(direction * np.diff(q[span, 2]) < 0):
                i += 1
                continue
            v1 = direction * (q[mid, 2] - q[i, 2]) / (t[mid] - t[i])
            v2 = direction * (q[j, 2] - q[mid, 2]) / (t[j] - t[mid])
            speed = (v1 + v2) / 2
            if min(v1, v2) < 0.4 or abs(v2 - v1) > max(0.55, 0.45 * speed):
                i += 1
                continue
            left, right = diag[:, 0].searchsorted([t[i], t[j]])
            if left == 0 or right == len(diag):
                i += 1
                continue
            d = diag[left-1:right+1]
            if (np.max(np.diff(d[:, 0])) > 0.22 or np.any(d[:, 5] != 1)
                    or np.any(d[:, 4] != 0) or np.any(direction * d[:, 2] <= 0)):
                i += 1
                continue
            # Same recording clock and joint: check driver q against pose CSV.
            expected = np.interp(d[:, 0], t, q[:, 2])
            if np.max(np.abs(expected - np.degrees(d[:, 1]))) > 0.15:
                i += 1
                continue
            base = np.interp(t[span], d[:, 0], d[:, 6]-d[:, 3])
            windows.append(Window(n, direction, np.median(q[span], axis=0), speed,
                                  np.median(tau[span]), np.median(tau[span]-base)))
            i = j + 1
    if not used_goals:
        raise ValueError("未找到时间重合且单独运动 J3 的成功轨迹，请核对两份日志")
    return windows


def match_windows(windows):
    pos = [w for w in windows if w.direction > 0]
    neg = [w for w in windows if w.direction < 0]
    candidates = []
    for i, up in enumerate(pos):
        for j, down in enumerate(neg):
            error = np.abs(up.angles-down.angles)
            dv = abs(up.speed-down.speed)
            if np.max(error) <= 0.5 and dv <= 0.5:
                candidates.append((error[2] + dv, i, j))
    pairs = []
    used_pos, used_neg = set(), set()
    for _, i, j in sorted(candidates):
        if i not in used_pos and j not in used_neg:
            pairs.append((pos[i], neg[j]))
            used_pos.add(i)
            used_neg.add(j)
    return pairs


def analyze_j3(pose_path, driver_path):
    windows = sliding_windows(pose_path, driver_path)
    pairs = match_windows(windows)
    print(f"合格滑动窗（约 96 ms）：正向 {sum(w.direction > 0 for w in windows)}，"
          f"反向 {sum(w.direction < 0 for w in windows)}；按实测角度和速度配对 {len(pairs)} 对")
    if not pairs:
        raise ValueError("缺少可比的双向滑动窗，无法估计；可重复相同的 J3 单轴往返")
    print("配对容差：各轴实测角度差 ≤0.5°，J3 实测速率差 ≤0.5°/s")
    for side, name in enumerate(("正向（角度增加）", "反向（角度减小）")):
        chosen = [p[side] for p in pairs]
        total = np.array([w.torque for w in chosen])
        residual = np.array([w.residual for w in chosen])
        print(f"{name}：来自 {len(set(w.goal for w in chosen))} 段运动，"
              f"实测角度 {min(w.angles[2] for w in chosen):.2f}～{max(w.angles[2] for w in chosen):.2f}°，"
              f"速率 {min(w.speed for w in chosen):.2f}～{max(w.speed for w in chosen):.2f}°/s")
        for label, values in (("反馈总力矩", total), ("扣除驱动重力与 trim 后的余量", residual)):
            lo, med, hi = np.percentile(values, [25, 50, 75])
            print(f"  {label}：中位 {med:+.2f} N·m，四分位范围 [{lo:+.2f}, {hi:+.2f}]")
    half = np.median([(a.residual - b.residual) / 2 for a, b in pairs])
    center = np.median([(a.residual + b.residual) / 2 for a, b in pairs])
    print(f"逐对余量半和的中位数 {center:+.2f} N·m（两方向共同的偏置估计）")
    print(f"逐对余量半差的中位数 {half:.2f} N·m（方向相关分量，含残余动态效应）")
    if len(pairs) < 10 or any(len({p[s].goal for p in pairs}) < 2 for s in (0, 1)):
        print("配对样本或重复行程较少，只作初估。")
