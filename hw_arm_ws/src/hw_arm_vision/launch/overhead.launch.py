#!/usr/bin/env python3
"""启动全局相机（顶部俯视 USB 摄像头）—— v4l2_camera 驱动

用法：
    ros2 launch hw_arm_vision overhead.launch.py

⚠️ 依赖：sudo apt install -y ros-jazzy-v4l2-camera

⚠️ 这台相机的三个坑（都已写进 config/overhead.yaml，这里记结论）：

  ① **自动曝光是坏的**：auto_exposure=3(自动) 会给出**全黑**画面。
     → yaml 里钉死 auto_exposure=1（手动）+ exposure_time_absolute=10。

  ② **brightness 默认 128 太高，是噪声主因**：
         brightness=128 -> 亮度 232、满屏噪点
         brightness= 30 -> 亮度 115、噪声降 3 倍   ← yaml 用这个
     对这颗 UVC 芯片，brightness 实际起"模拟增益"的作用。

  ③ **设备只支持 USB 2.0**（bcdUSB=2.01）且 **v4l2_camera 不支持 MJPG**，
     所以只能 YUYV 640x480@25。1280x720 YUYV 实测只有 4.1 fps，不实用。

⚠️ 为什么 launch 里**不做 v4l2-ctl 预处理**：
   早先版本在起节点前跑 `v4l2-ctl --set-fmt-video=...MJPG`，
   结果把设备设成 MJPG，而 v4l2_camera 只支持 YUYV ——
   节点再协商一次，最后拿到空流（15 秒没有一帧）。
   现在分辨率和像素格式全部由 yaml 里的 `image_size` / `pixel_format`
   参数控制（这两个参数 v4l2_camera 0.7.3 是支持的）。

⚠️ 与 D435 的分工（设计决定，别混）：
    · 全局相机**没有深度** → OpenRUA 的 px2world.py 对它不可用
    · 它负责"看有哪些物体、在哪一片"（人/agent 看图判断）
    · 精确 3D 坐标交给腕部 D435
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("hw_arm_vision")
    default_cfg = os.path.join(pkg, "config", "overhead.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file", default_value=default_cfg,
            description="参数 yaml（分辨率/格式/V4L2 控制都在里面）"),
        DeclareLaunchArgument(
            "video_device", default_value="",
            description="留空则用 yaml 里的 video_device（推荐 by-id 稳定路径）"),

        LogInfo(msg="[hw_arm_vision] 全局相机：640x480 YUYV@25, 手动曝光, brightness=30"
                    "（自动曝光在这台机器上是坏的）"),

        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="overhead_camera",
            namespace="overhead",
            output="screen",
            parameters=[LaunchConfiguration("config_file")],
            # 话题：/overhead/image_raw、/overhead/camera_info
        ),
    ])
