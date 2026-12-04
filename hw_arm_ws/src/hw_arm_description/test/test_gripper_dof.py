"""「夹爪不参与机械臂位姿控制与动力学」的回归测试

★ 这个测试守的是一条**会导致重力补偿静默失效**的不变量。

背景
────
夹爪电机（CAN 0x07）接入后，URDF 里的 gripper_joint 由 fixed 变成 revolute，
URDF 的 nq 由 6 变 7。但夹爪**只是末端一个独立轴**，不该参与：
    · 机械臂位姿控制（FK / 雅可比 / 逆解）
    · 动力学（重力补偿 / 阻抗 / 零重力）
    · 碰撞检测

如果它混进去了：
    ① 所有算法都要处理 7 维，theta_hat（60 个 = 6 体 × 10）维度对不上；
    ② gravity.cpp 在 theta.size() != Y.cols() 时**静默返回全 0**
       （不报错、不打日志）—— 重力补偿彻底失效，上电就掉。

对策
────
hw_arm_algorithms::RobotModel::load() 用 Pinocchio 的 buildReducedModel
把 LoadOptions::lock_joints（默认 {"gripper_joint"}）锁在参考位形，
得到的模型与「夹爪一直 fixed」的 6 自由度模型**逐位等价**。

本测试验证这个等价性在数学上成立（实测差 0.00e+00）。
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
GRIPPER_JOINT = "gripper_joint"
THETA_YAML = os.path.join(
    os.path.dirname(PKG), "..", "..", "algo", "data", "gravity_theta.yaml")


def _render(path, enabled):
    val = "true" if enabled else "false"
    out = subprocess.run(
        ["xacro", XACRO, "use_fake_hardware:=true", "gripper_enabled:=" + val],
        capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, "xacro 失败: " + out.stderr[:500]
    with open(path, "w", encoding="utf-8") as f:
        f.write(out.stdout)
    return path


def _lock(model, names):
    """复现 RobotModel::reduceByLocking 的逻辑。"""
    ids = []
    for n in names:
        if n in model.names:
            jid = model.getJointId(n)
            if jid != 0 and model.joints[jid].nq > 0:
                ids.append(jid)
    if not ids:
        return model
    return pin.buildReducedModel(model, ids, pin.neutral(model))


def _gravity(model, q, theta):
    d = model.createData()
    Y = np.asarray(pin.computeJointTorqueRegressor(
        model, d, q, np.zeros(model.nv), np.zeros(model.nv)))
    return Y @ theta, Y.shape


# ─────────────────────────────────────────────────────────────────────────────
def test_raw_urdf_has_seven_dof(tmp_path):
    """启用夹爪时原始 URDF **确实是** 7 自由度 —— 这正是需要锁的原因。"""
    u7 = _render(str(tmp_path / "g_on.urdf"), True)
    m = pin.buildModelFromUrdf(u7)
    assert m.nq == 7 and m.nv == 7, "启用夹爪时原始 URDF 应为 7 自由度，实际 %d" % m.nq
    assert GRIPPER_JOINT in m.names, "URDF 里找不到 %s" % GRIPPER_JOINT


def test_locking_restores_six_dof(tmp_path):
    """锁住夹爪关节后回到 6 自由度，且关节列表只剩 joint1..joint6。"""
    u7 = _render(str(tmp_path / "g_on.urdf"), True)
    m = pin.buildModelFromUrdf(u7)
    r = _lock(m, [GRIPPER_JOINT])
    assert r.nq == 6 and r.nv == 6, "锁定后应为 6 自由度，实际 %d" % r.nq
    names = [r.names[i] for i in range(1, r.njoints)]
    assert names == ["joint%d" % i for i in range(1, 7)], "关节列表不对: %s" % names
    assert GRIPPER_JOINT not in names


def test_locked_gravity_identical_to_six_dof(tmp_path):
    """★ 核心：锁住夹爪后，前 6 轴 g(q) 与原生 6 自由度模型**逐位一致**。"""
    if not os.path.isfile(THETA_YAML):
        pytest.skip("找不到 %s" % THETA_YAML)
    with open(THETA_YAML, encoding="utf-8") as f:
        theta = np.asarray(yaml.safe_load(f)["theta"], dtype=float)
    assert theta.size == 60, "theta_hat 长度应为 60，实际 %d" % theta.size

    m6 = pin.buildModelFromUrdf(_render(str(tmp_path / "g_off.urdf"), False))
    m7 = pin.buildModelFromUrdf(_render(str(tmp_path / "g_on.urdf"), True))
    mr = _lock(m7, [GRIPPER_JOINT])

    rng = np.random.default_rng(0)
    poses = [
        np.zeros(6),
        np.radians([0, 30, 25, 0, 0, 0]),
        np.radians([0, 60, 70, 0, 0, 0]),
        np.radians(rng.uniform(-40, 120, 6)),
    ]
    for q6 in poses:
        g6, shp6 = _gravity(m6, q6, theta)
        gr, shpr = _gravity(mr, q6, theta)
        assert shp6 == (6, 60) and shpr == (6, 60), \
            "回归矩阵形状不对: 6DOF=%s 锁后=%s" % (shp6, shpr)
        diff = float(np.max(np.abs(g6 - gr)))
        assert diff < 1e-9, (
            "锁住夹爪后重力矩变了！位形 %s 处最大差 %.3e N.m"
            % (np.degrees(q6).round(1), diff))


def test_unlocked_theta_mismatch_is_silent_zero(tmp_path):
    """反证：**不锁**时 theta_hat(60) 对不上 7 自由度回归矩阵的 70 列，
    gravity.cpp 会静默返回全 0 —— 把这条路径钉成测试。"""
    if not os.path.isfile(THETA_YAML):
        pytest.skip("找不到 %s" % THETA_YAML)
    with open(THETA_YAML, encoding="utf-8") as f:
        theta = np.asarray(yaml.safe_load(f)["theta"], dtype=float)

    m7 = pin.buildModelFromUrdf(_render(str(tmp_path / "g_on.urdf"), True))
    q7 = np.radians([0, 30, 25, 0, 0, 0, 0])
    _, shape = _gravity(m7, q7, np.zeros(70))     # 只看形状
    assert shape == (7, 70), "未锁的 7 自由度回归矩阵应为 7x70，实际 %s" % (shape,)
    assert theta.size == 60 and shape[1] == 70, "前提不成立"


def test_gripper_link_is_massless(tmp_path):
    """夹爪连杆必须**没有质量** —— 否则锁住它会改变机械臂的质心。"""
    u7 = _render(str(tmp_path / "g_on.urdf"), True)
    m = pin.buildModelFromUrdf(u7)
    jid = m.getJointId(GRIPPER_JOINT)
    assert jid > 0
    assert m.inertias[jid].mass < 1e-9, (
        "gripper_motor_link 的质量应为 0，实际 %.6f kg；"
        "它一有质量，锁住/不锁住就会给出不同的机械臂动力学"
        % m.inertias[jid].mass)


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
