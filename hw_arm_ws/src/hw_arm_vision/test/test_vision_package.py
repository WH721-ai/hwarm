"""hw_arm_vision 的静态检查（不需要相机、不需要机器人）。

只验证三件事，任何一件挂了都说明包本身有问题：
  1. YAML 能解析，且关键字段在
  2. xacro 能展开成合法 URDF（相机宏的语法没错）
  3. 脚本能编译（py_compile），且没写死绝对路径

⚠️ 不做"相机能不能出图"这类检查 —— 那需要硬件，属于 check_camera.py 的职责。
"""

import glob
from pathlib import Path
import os
import py_compile
import subprocess
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_camera_yaml_parses():
    path = os.path.join(PKG, "config", "camera.yaml")
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    assert isinstance(cfg, dict)
    # 这几项错了会导致点云/对齐不可用
    assert cfg.get("align_depth.enable") is True, "必须开 depth-color 对齐，否则抓取没法用"
    assert cfg.get("pointcloud.enable") is True
    assert cfg.get("publish_tf") is False, "相机 TF 应由 URDF 提供，驱动不能自己发"
    # 分辨率格式必须是 WxHxFPS
    prof = cfg.get("depth_module.depth_profile")
    assert isinstance(prof, str) and prof.count("x") == 2, f"profile 格式不对: {prof}"


def test_hand_eye_yaml_parses():
    path = os.path.join(PKG, "config", "hand_eye.yaml")
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    assert "valid" in cfg
    assert len(cfg["translation"]) == 3
    assert len(cfg["quaternion"]) == 4
    board = cfg["board"]
    for k in ("squares_x", "squares_y", "square_length_m", "marker_length_m"):
        assert k in board, f"标定板定义缺 {k}"
    assert board["square_length_m"] > board["marker_length_m"], \
        "方格边长必须大于标记边长，否则 ChArUco 板不合法"


def test_d435_xacro_expands():
    """用 xacro 展开一个最小机器人，确认宏本身语法正确。"""
    xacro_path = os.path.join(PKG, "urdf", "d435_mount.xacro")
    assert os.path.isfile(xacro_path)

    wrapper = """<?xml version="1.0"?>
<robot name="probe" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="gr_baselink"/>
  <xacro:include filename="{p}"/>
  <xacro:d435_mount parent_link="gr_baselink" xyz="0 0 0.03" rpy="0 0 0"/>
</robot>
""".format(p=xacro_path)

    tmp = "/tmp/_hw_arm_vision_probe.urdf.xacro"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(wrapper)

    r = subprocess.run(["xacro", tmp], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, f"xacro 展开失败：\n{r.stderr}"

    out = r.stdout
    for frame in ("d435_link", "d435_depth_optical_frame", "d435_color_optical_frame"):
        assert frame in out, f"展开结果里没有 {frame}"
    # 光学系的固定旋转必须与 REP-103 一致
    assert "-1.5707963267948966" in out, "光学坐标系的 pi/2 旋转丢了"


@pytest.mark.parametrize("name", ["d435_mount.xacro", "overhead_mount.xacro"])
def test_xacro_files_are_wellformed_xml(name):
    """xacro 文件必须以合法 XML 开头。

    ★ 这个坑踩过两次：文件开头误写成 Python 的三引号（连续三个双引号），
      xacro 报 "XML parsing error: not well-formed (invalid token): line 1"。
      注释必须用 <!-- -->。
    """
    import xml.etree.ElementTree as ET
    path = os.path.join(PKG, "urdf", name)
    assert os.path.isfile(path), "找不到 %s" % path
    with open(path, encoding="utf-8") as f:
        head = f.read(200)
    assert not head.lstrip().startswith('"""'), (
        "%s 开头是三引号！xacro 文件必须用 <!-- --> 注释" % name)
    ET.parse(path)          # 非良构 XML 会在这里抛异常


def package_and_diagnostic_scripts():
    package = Path(PKG)
    diagnostics = package.parents[2] / "tools/diagnostics/vision"
    return [*package.joinpath("scripts").glob("*.py"), *diagnostics.glob("*.py")]


def test_scripts_compile():
    for p in package_and_diagnostic_scripts():
        py_compile.compile(p, doraise=True, cfile=str(p) + ".pyc")
        os.remove(str(p) + ".pyc")


def test_scripts_have_no_hardcoded_home():
    """脚本里不能出现写死的 /home/linux/... —— 换机器就炸。"""
    bad = []
    for p in package_and_diagnostic_scripts():
        with open(p, encoding="utf-8") as f:
            for i, line in enumerate(f, 1):
                if "/home/linux/" in line and not line.strip().startswith("#"):
                    bad.append(f"{os.path.basename(p)}:{i}")
    assert not bad, f"发现写死的家目录路径：{bad}"


def test_launch_files_compile():
    for p in glob.glob(os.path.join(PKG, "launch", "*.launch.py")):
        py_compile.compile(p, doraise=True, cfile=p + ".pyc")
        os.remove(p + ".pyc")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
