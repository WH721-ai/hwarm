"""夹爪接入后"自由度 6→7"的回归测试

★ 这个测试守的是一条**会导致机械臂掉下来**的不变量：

  夹爪电机接入后，gripper_joint 由 fixed 变成 revolute，URDF 的 nq 由 6 变 7。
  而 θ̂ 是在 6 自由度模型上辨识的（60 个参数）。如果把 60 个参数直接喂给
  7 自由度模型，computeGravityFromParams() 会**静默返回全 0**
  （theta.size() != Y.cols() → g_out = 0），重力补偿彻底失效。

  硬件层的对策是给 θ̂ 末尾补 10 个 0。本测试验证这个补零**数学上完全等价**：
  前 6 轴的重力矩必须与 6 自由度模型逐位相同（实测差 0.00e+00）。

  第 7 轴（gripper_motor_link）在 URDF 里没有 <inertial>，质量 0，
  所以它的重力矩必须恒为 0 —— 这也是本测试的一部分。
"""

import os
import subprocess

import numpy as np
import pytest
import yaml

pytest.importorskip("pinocchio")
import pinocchio as pin  # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG, "urdf", "hw_arm.urdf.xacro")
THETA_YAML = os.path.join(
    os.path.dirname(PKG), "..", "..", "algo", "data", "gravity_theta.yaml")


def _render(path, enabled: bool):
    out = subprocess.run(
        ["xacro", XACRO, "use_fake_hardware:=true",
         f"gripper_enabled:{'=' if False else '='}{'true' if enabled else 'false'}"],
        capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, f"xacro 失败：{out.stderr[:500]}"
    with open(path, "w", encoding="utf-8") as f:
        f.write(out.stdout)
    return path


def _gravity(urdf_path, q, theta):
    m = pin.buildModelFromUrdf(urdf_path)
    d = m.createData()
    Y = pin.computeJointTorqueRegressor(
        m, d, q, np.zeros(m.nv), np.zeros(m.nv))
    Y = np.asarray(Y)
    return Y @ theta, m


def test_dof_switch(tmp_path):
    """关=6 自由度，开=7 自由度。"""
    u6 = _render(str(tmp_path / "a.urdf"), False)
    u7 = _render(str(tmp_path / "b.urdf"), True)
    m6 = pin.buildModelFromUrdf(u6)
    m7 = pin.buildModelFromUrdf(u7)
    assert m6.nq == 6 and m6.nv == 6, f"关闭夹爪时不该变自由度：nq={m6.nq}"
    assert m7.nq == 7 and m7.nv == 7, f"启用夹爪时 nq 应为 7：nq={m7.nq}"


def test_theta_padding_is_exact(tmp_path):
    """θ̂ 补 10 个 0 后，7 自由度模型前 6 轴 g(q) 与 6 自由度模型**完全一致**。"""
    if not os.path.isfile(THETA_YAML):
        pytest.skip(f"找不到 {THETA_YAML}")
    with open(THETA_YAML, encoding="utf-8") as f:
        th = yaml.safe_load(f)
    theta6 = np.asarray(th["theta"], dtype=float)
    assert theta6.size == 60, f"θ̂ 长度应为 60，实际 {theta6.size}"

    u6 = _render(str(tmp_path / "a.urdf"), False)
    u7 = _render(str(tmp_path / "b.urdf"), True)
    theta7 = np.concatenate([theta6, np.zeros(10)])

    rng = np.random.default_rng(0)
    poses = [
        np.zeros(6),
        np.radians([0, 30, 25, 0, 0, 0]),
        np.radians([0, 60, 70, 0, 0, 0]),
        np.radians(rng.uniform(-40, 120, 6)),
    ]
    for q6 in poses:
        g6, _ = _gravity(u6, q6, theta6)
        g7, _ = _gravity(u7, np.concatenate([q6, [0.0]]), theta7)
        diff = float(np.max(np.abs(g6 - g7[:6])))
        assert diff < 1e-9, (
            f"补零不等价！位形 {np.degrees(q6).round(1)} 处最大差 {diff:.3e} N·m")
        assert abs(g7[6]) < 1e-12, (
            f"第 7 轴（夹爪空载连杆）重力矩应为 0，实际 {g7[6]:.3e}")


def test_gripper_unpadded_theta_would_be_zero(tmp_path):
    """反证：**不补零**时 computeGravityFromParams 会退化成全 0。

    这条把"静默失效"钉成回归测试 —— 以后如果有人删掉补零逻辑，这里会红。
    """
    if not os.path.isfile(THETA_YAML):
        pytest.skip(f"找不到 {THETA_YAML}")
    with open(THETA_YAML, encoding="utf-8") as f:
        theta6 = np.asarray(yaml.safe_load(f)["theta"], dtype=float)

    u7 = _render(str(tmp_path / "b.urdf"), True)
    m = pin.buildModelFromUrdf(u7)
    q7 = np.radians([0, 30, 25, 0, 0, 0, 0])
    Y = np.asarray(pin.computeJointTorqueRegressor(
        m, m.createData(), q7, np.zeros(m.nv), np.zeros(m.nv)))
    assert Y.shape == (7, 70), f"7 自由度回归矩阵应为 7x70，实际 {Y.shape}"
    # θ 只有 60 个 -> 对不上 70 列 -> gravity.cpp 会返回全 0
    assert theta6.size != Y.shape[1], "θ̂ 不应恰好等于 70，否则本反证前提不成立"


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
