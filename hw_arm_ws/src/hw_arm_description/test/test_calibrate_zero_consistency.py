"""calibrate_zero.py 里的关节表必须与代码/yaml 一致

★ 为什么需要这条测试：
  calibrate_zero.py 要**直接对电机发 0xFE（置零）**。
  它里面的 (CAN id, 电机型号, direction) 如果和实际装配不一致，
  就会**给错误的电机置零** —— 事后要重新标定全部关节，而且可能已经
  把某一台的固件零位搞坏了。

  这个坑已经在别处出现过一次：joint5 / joint6 的 CAN ID 是**交叉**的
  （joint_can_ids = "1 2 3 4 6 5"），很容易照着 "1..6" 顺序就写错了。

  所以这条测试把三处对齐：
    · calibrate_zero.py 的 ARM 表
    · hw_arm_hardware.hpp 的 MOTOR_TYPES
    · 生成的 URDF 里的 joint_can_ids / direction
"""

import importlib.util
import os
import re

import pytest

# .../src/hw_arm_description/test/  ->  上溯 4 层才到 .../hw_arm_ws
_WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))         # .../hw_arm_ws
_SCRIPT = os.path.join(_WS, "src", "hw_arm_description", "scripts",
                       "calibrate_zero.py")
_HPP = os.path.join(_WS, "src", "hw_arm_hardware", "include",
                    "hw_arm_hardware", "hw_arm_hardware.hpp")


def _load_script():
    if not os.path.isfile(_SCRIPT):
        pytest.skip("calibrate_zero.py 不在")
    spec = importlib.util.spec_from_file_location("calibrate_zero", _SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _motor_types():
    txt = open(_HPP, encoding="utf-8").read()
    # MotorType::DM10010L,  // joint1
    got = re.findall(r"MotorType::(DM\w+?),\s*//\s*joint(\d)", txt)
    assert got, "没解析到 MOTOR_TYPES"
    return {int(j): t.replace("DM", "") for t, j in got}


def _urdf_params():
    urdf = os.environ.get("HW_ARM_URDF", "")
    if not urdf or not os.path.isfile(urdf):
        pytest.skip("$HW_ARM_URDF 不可用")
    txt = open(urdf, encoding="utf-8").read()
    # ⚠️⚠️ 必须先剥掉 XML 注释！xacro 里 joint_can_ids 那一行是**被注释掉的**
    #    （2026-11-15 用 change_id 把电机固件 ID 真正交换过，所以保持默认）。
    #    不剥注释的话正则会被注释里那个旧值 "1 2 3 4 6 5" 骗到 —— 2026-12-06
    #    就是因此让 calibrate_zero.py 的交叉映射"通过"了测试，实际硬件走默认。
    txt = re.sub(r"<!--.*?-->", "", txt, flags=re.S)
    ids = re.search(r'<param name="joint_can_ids">([^<]*)</param>', txt)
    dr = re.search(r'<param name="direction">([^<]*)</param>', txt)
    assert dr, "URDF 里没有 direction"
    if ids:
        can = {i + 1: int(v, 0) for i, v in enumerate(ids.group(1).split())}
    else:
        # 没有 joint_can_ids 参数 = 硬件走默认映射 joint_i -> 0x0i
        can = {i + 1: i + 1 for i in range(6)}
    return can, {i + 1: int(v) for i, v in enumerate(dr.group(1).split())}


def test_can_ids_match_urdf():
    mod = _load_script()
    truth, _ = _urdf_params()
    for jn, cid, _mt, _d in mod.ARM:
        assert cid == truth[jn], (
            f"joint{jn} 的 CAN id：脚本写 0x{cid:02X}，"
            f"URDF 是 0x{truth[jn]:02X}")


def test_motor_types_match_header():
    mod = _load_script()
    truth = _motor_types()
    for jn, _cid, mt, _d in mod.ARM:
        assert mt == truth[jn], (
            f"joint{jn} 的电机型号：脚本写 {mt}，头文件是 {truth[jn]}")


def test_directions_match_urdf():
    mod = _load_script()
    _, truth = _urdf_params()
    for jn, _cid, _mt, d in mod.ARM:
        assert d == truth[jn], (
            f"joint{jn} 的 direction：脚本写 {d:+d}，URDF 是 {truth[jn]:+d}")


def test_joint5_and_joint6_can_ids_are_not_crossed():
    """★ 这一条单独测：joint5 = 0x05，joint6 = 0x06（**不是交叉的**）。

    历史：2026-11-15 joint5/joint6 的电机曾物理装反，当时是用 change_id
    把**电机固件 ID 真正交换**过来的（经临时 ID 7 中转），所以固件层面
    已经对齐，xacro 的 `joint_can_ids` 保持默认即可。

    ⚠️ 2026-12-06 修正：以前这条测试钉的是交叉映射（5->0x06 / 6->0x05），
    依据是 xacro 里**被注释掉**的那行。结果脚本和硬件不一致：dry-run 报
    "joint5 偏 54.96°"其实是 joint6，单关节置零会置到错的电机上。
    （--all 全置零不受影响，因为 6 台都置。）
    """
    mod = _load_script()
    ids = {jn: cid for jn, cid, _m, _d in mod.ARM}
    assert ids[5] == 0x05, f"joint5 应该是 CAN 0x05，脚本写 0x{ids[5]:02X}"
    assert ids[6] == 0x06, f"joint6 应该是 CAN 0x06，脚本写 0x{ids[6]:02X}"


def test_all_six_joints_covered():
    mod = _load_script()
    assert sorted(jn for jn, *_ in mod.ARM) == [1, 2, 3, 4, 5, 6]
    assert len({cid for _, cid, _, _ in mod.ARM}) == 6, "CAN id 有重复"
