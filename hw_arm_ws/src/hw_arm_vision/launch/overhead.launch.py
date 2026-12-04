#!/usr/bin/env python3
"""启动全局相机（顶部俯视）—— 普通 USB 720p 摄像头，V4L2 驱动

用法：
    ros2 launch hw_arm_vision overhead.launch.py
    ros2 launch hw_arm_vision overhead.launch.py video_device:=/dev/video2
    ros2 launch hw_arm_vision overhead.launch.py \\
        video_device:=/dev/v4l/by-id/usb-XXXX-video-index0 pixel_format:=YUYV

⚠️ 依赖：需要先装驱动
    sudo apt install -y ros-jazzy-v4l2-camera

⚠️ 与 D435 的分工（这是设计决定，别混）：
    · 全局相机**没有深度** → OpenRUA 的 px2world.py 对它不可用
    · 它负责"看有哪些物体、在哪一片"（人/agent 看图判断）
    · 精确 3D 坐标交给腕部 D435
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool(s):
    return s.strip().lower() in ("1", "true", "yes", "on")


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("hw_arm_vision")

    device = LaunchConfiguration("video_device").perform(context)
    config_file = LaunchConfiguration("config_file").perform(context) or ""
    if not config_file:
        config_file = os.path.join(pkg, "config", "overhead.yaml")

    # 命令行给的覆盖配置文件的默认值（方便现场快速试不同分辨率）
    params = {}
    for name, la in (
        ("image_size", "image_size"),
        ("time_per_frame", "time_per_frame"),
    ):
        raw = LaunchConfiguration(la).perform(context).strip()
        if raw:
            try:
                params[name] = [int(v) for v in raw.replace(",", " ").split()]
            except ValueError:
                pass
    for name in ("pixel_format", "output_encoding", "frame_id"):
        raw = LaunchConfiguration(name).perform(context).strip()
        if raw:
            params[name] = raw

    actions = [
        LogInfo(msg=f"[hw_arm_vision] 全局相机 device={device} "
                    f"config={config_file}"),
        LogInfo(msg="[hw_arm_vision] 全局相机没有深度流 —— 只用于「看」，"
                    "精确 3D 走腕部 D435"),
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="overhead_camera",
            namespace="overhead",
            output="screen",
            parameters=[config_file, params] if params else [config_file],
            # namespace=overhead 之后话题自动是：
            #     /overhead/image_raw
            #     /overhead/camera_info
            # （v4l2_camera 默认就发布 image_raw / camera_info，不需要 remap）
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "video_device", default_value="",
            description="覆盖 yaml 里的 video_device（推荐给 by-id 稳定路径）"),
        DeclareLaunchArgument(
            "config_file", default_value="",
            description="参数 yaml；默认本包的 config/overhead.yaml"),
        DeclareLaunchArgument(
            "image_size", default_value="",
            description='如 "1280 720"；留空用 yaml 里的值'),
        DeclareLaunchArgument(
            "time_per_frame", default_value="",
            description='如 "1 25"；留空用 yaml 里的值'),
        DeclareLaunchArgument(
            "pixel_format", default_value="",
            description="MJPG 或 YUYV；留空用 yaml 里的值"),
        DeclareLaunchArgument(
            "output_encoding", default_value="",
            description="bgr8 或 mono8；留空用 yaml 里的值"),
        DeclareLaunchArgument(
            "frame_id", default_value="",
            description="留空用 yaml 里的值（overhead_optical_frame）"),
        OpaqueFunction(function=launch_setup),
    ])
