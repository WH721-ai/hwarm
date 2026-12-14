#!/usr/bin/env python3
"""阻抗测试的**纯分析**部分 —— 不依赖 ROS / rclpy，可离线单测

单独拆出来的原因：
  `impedance_test.py` 在模块级要 import rclpy 来定义 Node 子类，
  于是**没有 source ROS 环境的 pytest 一 import 就崩**，
  没法对噪声指标、恢复时间这些算法做回归测试。

  所以把"给定一段采样 -> 算出指标"这段纯逻辑放这里，
  用合成轨迹就能验证，不需要真机。

术语：
    q0      基线位形（进入阻抗、稳定后的那一点）
    dev     q(t) − q0，偏移
    peak    推到的最大偏移（按所有关节的绝对值取最大那一刻）
    resid   松手静置后的残余偏移（应该接近 0）
    back    从峰值回到"残余的 1.1 倍"以内用了多久
    stiff   |τ| / |Δq|  —— 等效刚度，与设定的 impedance.kp 对比
    osc     松手后偏移方向翻转的次数（≥2 说明欠阻尼在振荡）
"""

from __future__ import annotations

import math

import numpy as np

RAD2DEG = 180.0 / math.pi


def fmt_q(q) -> str:
    return "[" + " ".join(f"{v * RAD2DEG:+7.2f}" for v in q) + "]"


def analyse(samples, q0, kp_set):
    """从采样里提取阻抗行为指标。

    参数：
        samples : [(t, q(6), dq(6), tau(6) 或 None), ...]
        q0      : 基线位形（6,）单位 rad
        kp_set  : 设定阻抗 kp（6,），用于对比；未知就传 nan

    返回 dict：peak / t_peak / resid / back / stiff / osc / kp_set / n
    """
    if not samples:
        raise ValueError("没有采样")

    T = np.array([s[0] for s in samples], dtype=float)
    Q = np.array([s[1] for s in samples], dtype=float)
    has_tau = all(s[3] is not None for s in samples)
    TAU = (np.array([s[3] for s in samples], dtype=float) if has_tau
           else np.full_like(Q, np.nan))

    T = T - T[0]
    dev = Q - q0

    # ① 峰值：所有关节里绝对偏移最大的那一刻
    mag = np.abs(dev).max(axis=1)
    i_peak = int(np.argmax(mag))
    peak = dev[i_peak].copy()
    t_peak = float(T[i_peak])

    # ② 残余：末尾 10% 的均值（避开单点抖动）
    tail = dev[max(int(len(dev) * 0.9), 0):]
    resid = tail.mean(axis=0)

    # ③ 恢复时间：峰值之后第一次全部满足 |dev| <= |resid|*1.1 + 1 mrad
    ok_level = np.abs(resid) * 1.1 + 1e-3
    back = None
    for k in range(i_peak, len(dev)):
        if np.all(np.abs(dev[k]) <= ok_level):
            back = float(T[k] - t_peak)
            break

    # ④ 等效刚度（只算真被推动过的轴：>0.5°）
    stiff = np.full(6, np.nan)
    if has_tau:
        tau_pk = TAU[i_peak]
        for j in range(6):
            if abs(peak[j]) > math.radians(0.5):
                stiff[j] = abs(tau_pk[j]) / abs(peak[j])

    # ⑤ 振荡：峰值之后偏移符号翻转次数（看被推最多的那根轴）
    osc = 0
    after = dev[i_peak:]
    if len(after) > 10:
        j_max = int(np.argmax(np.abs(peak)))
        sgn = np.sign(after[:, j_max])
        for k in range(1, len(sgn)):
            if sgn[k] != 0 and sgn[k - 1] != 0 and sgn[k] != sgn[k - 1]:
                osc += 1

    return dict(peak=peak, t_peak=t_peak, resid=resid, back=back,
                stiff=stiff, osc=osc, kp_set=np.asarray(kp_set, dtype=float),
                n=len(samples), has_tau=has_tau)


def report(r) -> list[str]:
    """把指标变成可读的行（返回 list，方便测试与复用）。"""
    out = ["", "═" * 70, " 结果", "═" * 70,
           f"  采样 {r['n']} 点，峰值出现在 {r['t_peak']:.2f} s", ""]
    out.append(f"  {'关节':<10}{'峰值偏移':>12}{'残余偏移':>12}"
               f"{'等效刚度':>12}{'设定 kp':>10}")
    for j in range(6):
        st = "   —  " if math.isnan(r["stiff"][j]) else f"{r['stiff'][j]:7.2f}"
        out.append(f"  joint{j+1:<5}{r['peak'][j]*RAD2DEG:>+11.2f}°"
                   f"{r['resid'][j]*RAD2DEG:>+11.2f}°"
                   f"{st:>12}{r['kp_set'][j]:>10.1f}")

    back_txt = "未恢复" if r["back"] is None else f"{r['back']:.2f} s"
    out.append("")
    out.append(f"  恢复时间（峰值 → 回到残余 1.1 倍内）：{back_txt}")
    out.append(f"  松手后方向翻转次数：{r['osc']}"
               + ("  ⚠️ 有振荡（欠阻尼，kd 偏小）" if r["osc"] >= 2 else ""))

    max_peak = float(np.max(np.abs(r["peak"]))) * RAD2DEG
    max_resid = float(np.max(np.abs(r["resid"]))) * RAD2DEG
    out.append("")
    out.append("  判据：")
    out.append(f"    最大偏移 {max_peak:.2f}°  "
               + ("✅ 在安全范围" if max_peak < 30
                  else "⚠️ 推到 >30°，注意别碰限位"))
    out.append(f"    残余偏移 {max_resid:.2f}°  "
               + ("✅ 基本回中" if max_resid < 1.0
                  else "⚠️ 回不到原位，可能有恒定外力/摩擦死区"))

    valid = [(j, r["stiff"][j], r["kp_set"][j]) for j in range(6)
             if not math.isnan(r["stiff"][j])
             and not math.isnan(r["kp_set"][j]) and r["kp_set"][j] > 0]
    if valid:
        out.append("")
        out.append("  等效刚度 vs 设定 kp：")
        for j, s, k in valid:
            ratio = s / k
            out.append(f"    joint{j+1} 实测 {s:6.2f} / 设定 {k:5.1f} = "
                       f"{ratio:4.2f}  {'✅' if 0.6 <= ratio <= 1.6 else '⚠️'}")
        out.append("    ⚠️ 若实测远小于设定：摩擦吃掉了位移，或重力前馈在帮着顶")
    return out
