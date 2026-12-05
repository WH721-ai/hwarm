"""impedance_core 的回归测试 —— 用**合成轨迹**，不需要真机/ROS

★ 这里测的每一条都对应现场会遇到的真实情况：
   · 正常柔顺回中          -> test_ideal_second_order_recovery
   · 摩擦吃掉位移          -> test_friction_reduces_apparent_stiffness
   · 过阻尼不振荡          -> test_overdamped_has_no_oscillation
   · 恒定外力导致回不到原位 -> test_constant_force_leaves_residual
   · 重力前馈在"帮着顶"     -> test_gravity_feedforward_lowers_apparent_stiffness
   · 没推动过（采样无效）   -> test_no_push_detected
"""

import math
import os
import sys

import numpy as np
import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE), "scripts"))
sys.path.insert(0, _HERE)

from impedance_core import analyse, fmt_q, report  # noqa: E402

KP = np.array([15.0, 20.0, 15.0, 4.0, 2.0, 2.0])
Q0 = np.array([0.0, math.radians(30), math.radians(25), 0.0, 0.0, 0.0])


def _synth(axis=1, push_deg=-10.0, hold_s=1.5, total_s=8.0, dt=0.01,
           mass=2.0, zeta=0.6, tau_scale=1.0, residual_deg=0.0,
           friction=0.0):
    """造一段"推 -> 松手 -> 回零"的轨迹。

    friction: 0~1，模拟摩擦吃掉的比例（1=完全不动，0=理想）
    residual_deg: 松手后回不到的残余（恒定外力造成的）
    tau_scale: 等效刚度相对 kp 的比例（重力前馈"帮着顶"会 <1）
    """
    N = int(total_s / dt)
    t = np.arange(N) * dt
    kp_j = KP[axis]
    wn = math.sqrt(kp_j / mass)
    wd = wn * math.sqrt(max(1 - zeta ** 2, 1e-9))

    dev = np.empty(N)
    for k, tt in enumerate(t):
        if tt < hold_s:
            dev[k] = push_deg
        else:
            a = tt - hold_s
            dev[k] = push_deg * math.exp(-zeta * wn * a) * math.cos(wd * a)
    dev = np.radians(dev) * (1.0 - friction) + math.radians(residual_deg)

    Q = np.tile(Q0, (N, 1))
    Q[:, axis] += dev
    TAU = np.zeros((N, 6))
    # 实测力矩 ≈ 设定 kp × 位移 × 比例（方向相反）
    TAU[:, axis] = -dev * kp_j * tau_scale
    return [(t[k], Q[k], np.zeros(6), TAU[k]) for k in range(N)]


# ─────────────────────────────────────────────────────────────────────────────
def test_ideal_second_order_recovery():
    """理想情况：峰值 = 推的量，残余≈0，等效刚度 = 设定 kp。"""
    r = analyse(_synth(), Q0, KP)
    assert abs(r["peak"][1] * 180 / math.pi - (-10.0)) < 0.05
    # ⚠️ 指数衰减在有限时长内不会严格到 0（8 s 后还剩 7.6e-5°=1.3e-6 rad），
    #    这是物理正确的结果，不是 bug。阈值取 1e-3°（远低于任何编码器分辨率）。
    assert abs(r["resid"][1] * 180 / math.pi) < 1e-3
    assert abs(r["stiff"][1] / KP[1] - 1.0) < 0.02, "等效刚度应等于设定 kp"
    assert r["back"] is not None and 0.5 < r["back"] < 4.0


def test_friction_reduces_apparent_stiffness():
    """摩擦吃掉一半位移：位移变小，但力矩是按小位移算的，
    所以 |τ|/|Δq| 仍等于 kp —— 这条测的是"位移被吃掉"本身。"""
    r_free = analyse(_synth(friction=0.0), Q0, KP)
    r_fric = analyse(_synth(friction=0.5), Q0, KP)
    assert abs(r_fric["peak"][1]) < abs(r_free["peak"][1]) * 0.6
    # 刚度比值不变（因为 τ 也是按同样的位移算的）
    assert abs(r_fric["stiff"][1] / KP[1] - 1.0) < 0.02


def test_gravity_feedforward_lowers_apparent_stiffness():
    """★ 现场最常见的误判：重力前馈在帮着顶，
    实测 |τ|/|Δq| 远小于设定 kp。脚本必须能看出来。"""
    r = analyse(_synth(tau_scale=0.4), Q0, KP)
    ratio = r["stiff"][1] / KP[1]
    assert ratio < 0.5
    txt = "\n".join(report(r))
    assert "⚠️" in txt, "应给出警告"


def test_overdamped_has_no_oscillation():
    """过阻尼（zeta=1.5）松手后不该来回摆。"""
    r = analyse(_synth(zeta=1.5), Q0, KP)
    assert r["osc"] < 2, f"过阻尼却有 {r['osc']} 次方向翻转"


def test_underdamped_oscillates():
    """欠阻尼（zeta=0.25）应该被识别为振荡。"""
    r = analyse(_synth(zeta=0.25, total_s=12.0), Q0, KP)
    assert r["osc"] >= 2


def test_constant_force_leaves_residual():
    """恒定外力（比如线缆拉扯）：松手后回不到原位。"""
    r = analyse(_synth(residual_deg=2.0), Q0, KP)
    assert abs(r["resid"][1] * 180 / math.pi - 2.0) < 0.2
    txt = "\n".join(report(r))
    assert "回不到原位" in txt


def test_no_push_detected():
    """完全没推动：峰值≈0，刚度算不出来（nan）但不应崩。"""
    N = 400
    t = np.arange(N) * 0.01
    samples = [(t[k], Q0.copy(), np.zeros(6), np.zeros(6)) for k in range(N)]
    r = analyse(samples, Q0, KP)
    assert np.max(np.abs(r["peak"])) < 1e-9
    assert math.isnan(r["stiff"][1]), "没推动时不应给出刚度"
    report(r)                       # 不应抛异常


def test_no_effort_still_works():
    """/joint_states 没有 effort 时，除刚度外其它指标仍要算出来。"""
    samples = [(s[0], s[1], s[2], None) for s in _synth()]
    r = analyse(samples, Q0, KP)
    assert not r["has_tau"]
    assert np.all(np.isnan(r["stiff"]))
    assert abs(r["peak"][1] * 180 / math.pi - (-10.0)) < 0.05
    report(r)


def test_empty_samples_raises():
    with pytest.raises(ValueError):
        analyse([], Q0, KP)


def test_fmt_q():
    s = fmt_q(np.radians([0, 30, -90, 0, 0, 180]))
    assert "+30.00" in s and "-90.00" in s and "+180.00" in s


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
