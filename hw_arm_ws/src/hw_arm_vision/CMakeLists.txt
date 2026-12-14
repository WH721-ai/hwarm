cmake_minimum_required(VERSION 3.16)
project(hw_arm_vision NONE)

find_package(ament_cmake REQUIRED)

# ─────────────────────────────────────────────────────────────────────────────
# 这个包没有 C++ 编译单元。
#
# 视觉本体（RealSense 驱动）用 apt 的官方包，版本与本机源码完全一致：
#   ros-jazzy-librealsense2           2.59.1
#   ros-jazzy-realsense2-camera       4.59.1
#   ros-jazzy-realsense2-camera-msgs  4.59.1
#   ros-jazzy-realsense2-description  4.59.1
# 所以这里只安装 launch / config / urdf / scripts。
# 用 `project(... NONE)` 明确表态：不编译任何 C/C++。
# ─────────────────────────────────────────────────────────────────────────────

install(DIRECTORY launch config urdf
        DESTINATION share/${PROJECT_NAME})

# ⚠️ 脚本必须装到 lib/${PROJECT_NAME}，`ros2 run hw_arm_vision xxx.py` 才找得到。
#    装到 share/ 只有文件、没有可执行入口，ros2 run 会报 "No executable found"。
install(PROGRAMS
          scripts/hand_eye_calibrate.py
          scripts/hand_eye_solver.py
        DESTINATION lib/${PROJECT_NAME})

# 完整仓库保留三个诊断工具原来的 ros2 run 入口。
set(VISION_DIAGNOSTICS "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/diagnostics/vision")
if(IS_DIRECTORY "${VISION_DIAGNOSTICS}")
  install(PROGRAMS
    "${VISION_DIAGNOSTICS}/camera_test.py"
    "${VISION_DIAGNOSTICS}/check_camera.py"
    "${VISION_DIAGNOSTICS}/pointcloud_probe.py"
    DESTINATION lib/${PROJECT_NAME})
endif()

# README 一起装上，`ros2 pkg prefix` 之后能直接看
install(FILES README.md
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # 只做静态检查（YAML 能解析、xacro 能展开、脚本能 import），不依赖相机
  ament_add_pytest_test(test_vision_package test/test_vision_package.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR})
  # 手眼标定求解器：用合成真值测，不需要相机/机器人
  ament_add_pytest_test(test_hand_eye_solver test/test_hand_eye_solver.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts)
endif()

ament_package()
