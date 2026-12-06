#!/usr/bin/env python3
"""用 ros2 launch 起 MuJoCo viewer（脚本版见 scripts/launch_mujoco.py）。

    ros2 launch hw_arm_mujoco mujoco.launch.py
    ros2 launch hw_arm_mujoco mujoco.launch.py mode:=torque
    ros2 launch hw_arm_mujoco mujoco.launch.py duration:=2.0
    ros2 launch hw_arm_mujoco mujoco.launch.py headless:=true

⚠️ 为什么用 ExecuteProcess 而不是 launch_ros.actions.Node：
   `Node` 是给 **ROS 节点**用的，ros2 launch 会**自动追加 `--ros-args`**。
   而 launch_mujoco.py 是**纯 argparse 脚本**（不 import rclpy），
   收到 --ros-args 直接：
       launch_mujoco.py: error: unrecognized arguments: --ros-args
       [ERROR] process has died [exit code 2]
   换成 ExecuteProcess 就完全绕开 ROS 的参数解析。
   （也可以改脚本去吃掉 --ros-args，但那是给一个不碰 ROS 的脚本
     硬塞 ROS 概念，不如在 launch 层解决。）

注意：本 launch **不做** URDF→MJCF 转换。若 mjcf/scene.xml 不存在，
先运行：python3 scripts/urdf_to_mjcf.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory("hw_arm_mujoco")
    script = os.path.join(share, "scripts", "launch_mujoco.py")
    scene = os.path.join(share, "mjcf", "scene.xml")

    mode = LaunchConfiguration("mode").perform(context)
    duration = LaunchConfiguration("duration").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower()
    period = LaunchConfiguration("print_period").perform(context)
    scene_override = LaunchConfiguration("scene").perform(context).strip()
    if scene_override:
        scene = scene_override
    qpos = LaunchConfiguration("qpos").perform(context).strip()
    print_links = LaunchConfiguration("print_links").perform(context).lower()

    cmd = [script, "--scene", scene, "--mode", mode,
           "--duration", duration, "--print-period", period]
    if headless in ("true", "1", "yes"):
        cmd.append("--headless")
    if qpos:
        cmd += ["--qpos", qpos]
    if print_links in ("true", "1", "yes"):
        cmd.append("--print-links")

    return [
        LogInfo(msg=f"[hw_arm_mujoco] scene={scene} mode={mode} "
                    f"duration={duration} headless={headless}"),
        LogInfo(msg=f"[hw_arm_mujoco] cmd = {' '.join(cmd)}"),
        ExecuteProcess(cmd=cmd, output="screen", emulate_tty=True),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="gravity",
                              choices=["gravity", "torque"],
                              description="gravity=ctrl 恒 0 自由下坠；"
                                          "torque=viewer 滑条手动给力矩"),
        DeclareLaunchArgument("duration", default_value="0",
                              description=">0 时跑这么多仿真秒后自动退出"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="true=不开 viewer（CI / SSH 用）"),
        DeclareLaunchArgument("print_period", default_value="0.1",
                              description="终端打印周期（仿真秒）"),
        DeclareLaunchArgument("scene", default_value="",
                              description="覆盖 scene.xml 路径（留空用包内的）"),
        DeclareLaunchArgument("qpos", default_value="",
                              description="直接指定 6 个关节角（**度**），"
                                          "覆盖 keyframe。例：qpos:=\"0 90 0 0 0 0\""),
        DeclareLaunchArgument("print_links", default_value="false",
                              description="true=打印每段连杆的朝向和与地面夹角"),
        OpaqueFunction(function=launch_setup),
    ])
