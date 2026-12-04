#!/usr/bin/env python3
"""启动 D435（eye-in-hand），参数名与官方 rs_launch.py 完全一致。

用法：
    ros2 launch hw_arm_vision camera.launch.py
    ros2 launch hw_arm_vision camera.launch.py \\
        depth_module.depth_profile:=480x270x30 \\
        rgb_camera.color_profile:=480x270x30          # USB 2.1 时降级用
    ros2 launch hw_arm_vision camera.launch.py serial_no:=143322070212

⚠️ 与官方 rs_launch.py 的唯一区别是 **publish_tf 被强制成 false**：
   相机装在夹爪末端，位姿由 URDF 的固定关节 + robot_state_publisher 决定。
   让驱动自己发 TF 会和 URDF 打架（RViz 里点云"抖动"或"飞走"）。
   代价：必须在 hw_arm.urdf.xacro 里 include urdf/d435_mount.xacro，
        否则 d435_link 这些 frame 不存在，点云转不到 base_link。

⚠️ 这里**故意不新增**自定义 launch 参数：
   rs_launch.py 会遍历 context.launch_configurations 并对不认识的键打警告，
   多声明一个参数就多三行黄色警告。所以参数名直接用官方那套。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("hw_arm_vision")
    rs_pkg = get_package_share_directory("realsense2_camera")

    default_config = os.path.join(pkg, "config", "camera.yaml")

    return LaunchDescription([
        # ── 我们额外声明的，只有 config_file（rs_launch 原生支持）──
        DeclareLaunchArgument(
            "config_file", default_value=default_config,
            description="参数 yaml；默认本包的 config/camera.yaml"),

        # ── 下面全部是 rs_launch.py 原生支持的参数名，只提供更合适的默认值 ──
        DeclareLaunchArgument(
            "camera_name", default_value="d435",
            description="决定 frame 前缀：d435_link / d435_depth_optical_frame"),
        DeclareLaunchArgument(
            "camera_namespace", default_value="",
            description="话题命名空间；空串 -> /d435/..."),
        DeclareLaunchArgument(
            "depth_module.depth_profile", default_value="640x480x30",
            description="深度分辨率x帧率；USB 2.1 时用 480x270x15"),
        DeclareLaunchArgument(
            "rgb_camera.color_profile", default_value="640x480x30",
            description="彩色分辨率x帧率；USB 2.1 时用 480x270x15"),
        DeclareLaunchArgument(
            "serial_no", default_value="",
            description="多台 D435 时用序列号指定"),
        DeclareLaunchArgument(
            "align_depth.enable", default_value="true"),
        DeclareLaunchArgument(
            "enable_sync", default_value="true"),
        DeclareLaunchArgument(
            "pointcloud.enable", default_value="true"),
        # ⚠️ 这一条是重点：TF 交给 URDF
        DeclareLaunchArgument(
            "publish_tf", default_value="false"),

        LogInfo(msg=[
            "[hw_arm_vision] 启动 D435：profile=",
            LaunchConfiguration("depth_module.depth_profile"),
            "  name=", LaunchConfiguration("camera_name"),
            "  publish_tf=false（相机 TF 由 URDF 提供）",
        ]),
        LogInfo(msg="[hw_arm_vision] 若 TF 里查不到 d435_link，"
                    "说明 hw_arm.urdf.xacro 没 include d435_mount.xacro"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rs_pkg, "launch", "rs_launch.py")),
            launch_arguments={
                "camera_name": LaunchConfiguration("camera_name"),
                "camera_namespace": LaunchConfiguration("camera_namespace"),
                "depth_module.depth_profile":
                    LaunchConfiguration("depth_module.depth_profile"),
                "rgb_camera.color_profile":
                    LaunchConfiguration("rgb_camera.color_profile"),
                "serial_no": LaunchConfiguration("serial_no"),
                "align_depth.enable": LaunchConfiguration("align_depth.enable"),
                "enable_sync": LaunchConfiguration("enable_sync"),
                "pointcloud.enable": LaunchConfiguration("pointcloud.enable"),
                "publish_tf": LaunchConfiguration("publish_tf"),
                "config_file": LaunchConfiguration("config_file"),
            }.items(),
        ),
    ])
