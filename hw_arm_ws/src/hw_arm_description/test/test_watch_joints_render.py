"""watch_joints.py 的渲染逻辑测试（不需要 ROS / 硬件）

★ 为什么值得测：
  这是排查"joint_states 冻住 / 机械臂不跟随"时唯一能看的界面。
  如果它把 **帧延迟** 或 **离限位距离** 算错，就会把故障看成功。

  尤其是帧延迟 —— 那个数字是判断"关节是否还在刷新"的唯一依据。
"""

import importlib.util
import math
import os
import sys
import types

import numpy as np
import pytest

_WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
_SCRIPT = os.path.join(_WS, "src", "hw_arm_description", "scripts",
                       "watch_joints.py")

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _load():
    """注入假 rclpy / sensor_msgs，让脚本能在没有 ROS 的环境里 import。"""
    fake = types.ModuleType("rclpy")
    fake.init = lambda: None
    fake.shutdown = lambda: None
    fake.spin_once = lambda *a, **k: None
    fake.ok = lambda: True
    nm = types.ModuleType("rclpy.node")
    nm.Node = object
    msgs = types.ModuleType("sensor_msgs.msg")

    class JointState:
        pass

    msgs.JointState = JointState
    for n, m in (("rclpy", fake), ("rclpy.node", nm),
                 ("sensor_msgs", types.ModuleType("sensor_msgs")),
                 ("sensor_msgs.msg", msgs)):
        sys.modules.setdefault(n, m)

    spec = importlib.util.spec_from_file_location("watch_joints", _SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeWatcher:
    def __init__(self, q, dq=None, tau=None, age=0.016, hz=57.3, n=100):
        self.q, self.dq, self.tau = q, dq, tau
        self._age, self._hz, self.n = age, hz, n

    def age(self):
        return self._age

    def hz(self):
        return self._hz


LIMITS = [(-180.0, 180.0), (-2.10, 179.81), (-1.40, 175.97),
          (-194.07, 32.15), (-70.97, 70.16), (-360.0, 360.0)]
Q = np.radians([-13.54, 42.81, 34.20, -0.47, 42.98, 1.30])


def test_all_six_joints_rendered():
    m = _load()
    lines = m.render(FakeWatcher(Q), LIMITS, Q, False, False)
    txt = "\n".join(lines)
    for j in JOINTS:
        assert j in txt


def test_frame_age_is_reported_in_ms():
    """★ 帧延迟必须出现 —— 这是判断 joint_states 是否冻住的关键。"""
    m = _load()
    txt = "\n".join(m.render(FakeWatcher(Q, age=0.016), LIMITS, Q, False, False))
    assert "16 ms" in txt

    txt = "\n".join(m.render(FakeWatcher(Q, age=0.8), LIMITS, Q, False, False))
    assert "800 ms" in txt


def test_no_frames_yet_is_visible():
    m = _load()

    class W(FakeWatcher):
        def __init__(self):
            super().__init__(None)
            self.q = None

        def age(self):
            return None

    txt = "\n".join(m.render(W(), LIMITS, None, False, False))
    assert "从未收到帧" in txt


def test_baseline_offset():
    m = _load()
    q2 = Q.copy()
    q2[1] += math.radians(5.0)
    txt = "\n".join(m.render(FakeWatcher(q2), LIMITS, Q, False, False))
    assert "偏移[deg]" in txt
    assert "最大 |5.00|°" in txt


def test_limit_distance_is_correct():
    m = _load()
    # joint4 限位上限 32.15°，放到 30° -> 距上限 2.15°
    q = Q.copy()
    q[3] = math.radians(30.0)
    txt = "\n".join(m.render(FakeWatcher(q), LIMITS, None, False, False))
    line = [ln for ln in txt.split("\n") if "joint4" in ln][0]
    # 32.15° − 30.00° = 2.15°，:.1f 四舍五入到 2.1 或 2.2 都可能
    # （取决于 float 表示：math.radians(30)*RAD2DEG 未必精确等于 30.0）
    assert ("2.1" in line or "2.2" in line), line
    assert "224.1" in line, line          # 距下限 30 − (−194.07) = 224.07


def test_near_limit_is_flagged_with_color():
    m = _load()
    q = Q.copy()
    q[3] = math.radians(31.9)          # 距上限只有 0.25°
    txt = "\n".join(m.render(FakeWatcher(q), LIMITS, None, True, False))
    assert "\033[31m" in txt, "距限位 <1° 应该标红"


def test_missing_velocity_and_effort_does_not_crash():
    m = _load()
    txt = "\n".join(m.render(FakeWatcher(Q, dq=None, tau=None),
                             LIMITS, Q, False, False))
    assert "nan" in txt.lower() or "joint1" in txt


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
