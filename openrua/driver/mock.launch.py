#!/usr/bin/env python3
"""OpenRUA 第一阶段（mock）：hw_arm 假硬件 + 真 D435。

由 openrua/robot.mock.yaml 的 backend.launch 调起：

    ros2 launch ./driver/mock.launch.py

它只做两件事：
  ① 起 hw_arm_bringup/hw_arm.launch.py，use_fake_hardware:=true（不碰 CAN、不使能）
  ② 起 realsense2_camera/rs_launch.py，camera_namespace:='' 让话题落在 /camera/...

OpenRUA 停会话时对 launch 进程组发 SIGINT，ros2 launch 会把两个子 launch 一起收掉。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(package: str, filename: str, arguments: dict) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), "launch", filename)
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            # 假硬件：mock_components，无 CAN 访问；rviz 交给需要的人自己开
            _include(
                "hw_arm_bringup",
                "hw_arm.launch.py",
                {
                    "use_fake_hardware": "true",
                    "can_interface": "can0",  # 未使用，只为参数齐全
                    "rviz": "false",
                },
            ),
            # 真相机：话题 /camera/color/image_raw、/camera/aligned_depth_to_color/image_raw
            _include(
                "realsense2_camera",
                "rs_launch.py",
                {
                    "camera_namespace": "",
                    "align_depth.enable": "true",
                },
            ),
        ]
    )
