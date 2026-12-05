"""hand_eye_solver 的回归测试 —— 用**合成真值**，不需要相机和机器人

★ 这里测的每一条，都对应 OpenCV cv2.calibrateHandEye 的一个**真实陷阱**：

  陷阱 1：数学对不对？           -> test_recovers_ground_truth
  陷阱 2：有噪声时误差多大？       -> test_noise_level
  陷阱 3：**只绕一个轴转会怎样**？ -> test_single_axis_is_rejected
          实测：Tsai/Horaud 给出 90 mm 的错答案且**不报错**，
                Park 返回 NaN，Daniilidis 返回 2.9e16，只有 Andreff 抛异常。
  陷阱 4：姿态多样性不足？         -> test_low_rotation_spread_is_rejected
  陷阱 5：样本太少？               -> test_too_few_poses_is_rejected
  陷阱 6：输入顺序/长度不一致？    -> test_length_mismatch
"""

import math
import os
import sys

import cv2
import numpy as np
import pytest

# ⚠️ 本文件在 test/ 下，被测模块在 scripts/ 下 —— 路径要指到 scripts/
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE), "scripts"))
sys.path.insert(0, _HERE)

from hand_eye_solver import (  # noqa: E402
    MAX_RESIDUAL_M, analyse_poses, format_report, invert_transform,
    rotation_angle_deg, solve_hand_eye,
)


def _rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def _rnd_rot(rng, max_deg):
    return (_rot("x", rng.uniform(-max_deg, max_deg))
            @ _rot("y", rng.uniform(-max_deg, max_deg))
            @ _rot("z", rng.uniform(-max_deg, max_deg)))


def _make(n, max_deg, rot_noise=0.0, t_noise=0.0, seed=0, single_axis=False):
    """构造 (T_base_gripper, T_camera_target) 与真值 X。"""
    rng = np.random.default_rng(seed)
    X = np.eye(4)
    X[:3, :3] = _rot("y", -90) @ _rot("z", 15)
    X[:3, 3] = [0.02, -0.01, 0.09]
    T_bt = np.eye(4)
    T_bt[:3, 3] = [0.45, 0.0, 0.0]

    bg, ct = [], []
    for _ in range(n):
        T = np.eye(4)
        if single_axis:
            T[:3, :3] = _rot("z", rng.uniform(-30, 30))
            T[:3, 3] = [0.45, 0.0, 0.2]
        else:
            T[:3, :3] = _rnd_rot(rng, max_deg)
            T[:3, 3] = [rng.uniform(0.3, 0.6), rng.uniform(-0.25, 0.25),
                        rng.uniform(0.05, 0.35)]
        C = invert_transform(X) @ invert_transform(T) @ T_bt
        C2 = C.copy()
        if rot_noise:
            C2[:3, :3] = (_rot("x", rng.normal(0, rot_noise))
                          @ _rot("y", rng.normal(0, rot_noise))
                          @ _rot("z", rng.normal(0, rot_noise)) @ C[:3, :3])
        if t_noise:
            C2[:3, 3] = C[:3, 3] + rng.normal(0, t_noise, 3)
        bg.append(T)
        ct.append(C2)
    return bg, ct, X


# ─────────────────────────────────────────────────────────────────────────────
def test_recovers_ground_truth():
    """无噪声时应精确复原真值（证明坐标约定没搞反）。"""
    bg, ct, X = _make(18, 35)
    rep = solve_hand_eye(bg, ct)
    assert rep.ok, format_report(rep)
    assert rep.residual_m < 1e-9
    assert np.linalg.norm(rep.X[:3, 3] - X[:3, 3]) < 1e-9
    assert rotation_angle_deg(rep.X[:3, :3].T @ X[:3, :3]) < 1e-6


def test_noise_level():
    """视觉噪声 0.3° / 2 mm 时，平移误差应在 5 mm 以内。"""
    bg, ct, X = _make(18, 35, rot_noise=0.3, t_noise=0.002, seed=1)
    rep = solve_hand_eye(bg, ct)
    assert rep.ok, format_report(rep)
    err = np.linalg.norm(rep.X[:3, 3] - X[:3, 3])
    assert err < 0.005, f"平移误差 {err*1000:.2f} mm 偏大"


def test_single_axis_is_rejected():
    """★ 只绕一个轴转 —— OpenCV 会给出 90 mm 的错答案且不报错，必须被我们拦住。"""
    bg, ct, _ = _make(18, 0, rot_noise=0.3, t_noise=0.002, seed=3, single_axis=True)
    q = analyse_poses(bg)
    assert not q.ok, "单轴数据不该判为合格"
    assert any("轴" in p for p in q.problems)

    rep = solve_hand_eye(bg, ct)
    assert not rep.ok, "单轴数据必须被拒绝，而不是返回一个错答案"
    assert rep.X is None


def test_low_rotation_spread_is_rejected():
    """姿态只转 ±8° —— 旋转跨度不够，结果不可信。"""
    bg, ct, _ = _make(18, 8, rot_noise=0.3, t_noise=0.002, seed=2)
    q = analyse_poses(bg)
    assert q.rot_spread_deg < 30.0
    rep = solve_hand_eye(bg, ct)
    assert not rep.ok, "±8° 的姿态跨度应判失败"


def test_too_few_poses_is_rejected():
    bg, ct, _ = _make(5, 35, rot_noise=0.3, t_noise=0.002, seed=4)
    rep = solve_hand_eye(bg, ct)
    assert not rep.ok
    assert "位姿" in rep.reason


def test_length_mismatch():
    bg, ct, _ = _make(18, 35)
    rep = solve_hand_eye(bg, ct[:-1])
    assert not rep.ok
    assert "长度" in rep.reason


def test_good_data_reports_small_residual():
    """正常数据应该给出残差 < MAX_RESIDUAL_M 且五种方法一致。"""
    bg, ct, _ = _make(20, 40, rot_noise=0.2, t_noise=0.001, seed=7)
    rep = solve_hand_eye(bg, ct)
    assert rep.ok, format_report(rep)
    assert rep.residual_m < MAX_RESIDUAL_M
    assert rep.method_spread_m < 0.010, "五种方法分歧过大"
    assert rep.rotation_spread_deg < 1.5
    # 报告里要有每种方法的结果
    for name in ("Tsai", "Park", "Horaud", "Daniilidis", "Andreff"):
        assert name in rep.per_method


def test_format_report_is_readable():
    """诊断文本要能直接给用户/agent 看。"""
    bg, ct, _ = _make(18, 35, rot_noise=0.3, t_noise=0.002, seed=1)
    rep = solve_hand_eye(bg, ct)
    txt = format_report(rep)
    assert "位姿：" in txt
    assert "各方法：" in txt
    assert "✅" in txt or "❌" in txt


def test_invert_transform_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(20):
        T = np.eye(4)
        T[:3, :3] = _rnd_rot(rng, 180)
        T[:3, 3] = rng.normal(0, 0.3, 3)
        assert np.allclose(T @ invert_transform(T), np.eye(4), atol=1e-12)


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
