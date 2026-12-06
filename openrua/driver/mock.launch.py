#!/usr/bin/env python3
"""OpenRUA 第一阶段（mock）：hw_arm 假硬件 + 真 D435 + 虚拟夹爪。

由 openrua/robot.mock.yaml 的 backend.launch 调起：

    ros2 launch ./driver/mock.launch.py

它只做三件事：
  ① 起 hw_arm_bringup/hw_arm.launch.py：
       use_fake_hardware:=true（不碰 CAN、不使能）
       gripper_enabled:=true（虚拟夹爪关节 + GripperActionController）
  ② 起 hw_arm_vision/camera.launch.py：走项目自己的 D435 配置，
     话题 /d435/...，camera_name:=d435（与 URDF/相机类型文件对齐）
  ③ 不启动顶部 720p：它需要 v4l2 设备，拔掉就起不来；真机 profile 里再声明。

OpenRUA 停会话时对 launch 进程组发 SIGINT，ros2 launch 会把子 launch 一起收掉。

⚠️ D435 必须接 USB 3；只有 USB 2 时用：
   ros2 launch hw_arm_vision camera.launch.py \
       depth_module.depth_profile:=480x270x15 \
       rgb_camera.color_profile:=480x270x15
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
                    "gripper_enabled": "true",
                    "controllers": (
                        "joint_state_broadcaster,hw_arm_controller,"
                        "hw_arm_gripper_controller"
                    ),
                },
            ),
            # 真相机：走项目自己的配置（camera_name:=d435，publish_tf:=false）
            _include("hw_arm_vision", "camera.launch.py", {}),
        ]
    )
