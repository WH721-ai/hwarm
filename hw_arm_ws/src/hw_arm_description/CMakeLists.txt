cmake_minimum_required(VERSION 3.16)
project(hw_arm_description)

find_package(ament_cmake REQUIRED)

# ──────────────────────────────────────────────────────────────
# 构建期生成一份**展开好的 URDF**，装到 share/urdf/hw_arm.urdf
#
# 为什么需要：ros2_control 的硬件插件（以及 hw_arm_algorithms 的重力补偿）
# 需要一份磁盘上的 URDF 才能建 Pinocchio 模型 —— 运行时 `robot_description`
# 是 launch 里用 xacro 现场展开的字符串，插件拿不到。
#
# ⚠️ 改了 config/*.yaml 或 urdf/*.xacro 都要触发重新生成，
#    所以下面用 GLOB_RECURSE 把整个包设为依赖（踩过坑：只 DEPENDS 主 xacro
#    会导致改了惯量/限位后仍然用旧值）。
# ──────────────────────────────────────────────────────────────
find_program(XACRO_EXECUTABLE xacro)
if(XACRO_EXECUTABLE)
  set(GENERATED_URDF "${CMAKE_CURRENT_BINARY_DIR}/hw_arm.urdf")
  file(GLOB_RECURSE DESC_DEPS CONFIGURE_DEPENDS
       "${CMAKE_CURRENT_SOURCE_DIR}/urdf/*.xacro"
       "${CMAKE_CURRENT_SOURCE_DIR}/config/*.yaml")

  add_custom_command(
    OUTPUT  ${GENERATED_URDF}
    COMMAND ${XACRO_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/urdf/hw_arm.urdf.xacro
            use_fake_hardware:=false
            config_root:=${CMAKE_CURRENT_SOURCE_DIR}/config
            -o ${GENERATED_URDF}
    DEPENDS ${DESC_DEPS}
    COMMENT "展开 hw_arm.urdf.xacro → hw_arm.urdf（重力补偿/其它工具用）")

  add_custom_target(hw_arm_urdf ALL DEPENDS ${GENERATED_URDF})
  install(FILES ${GENERATED_URDF}
          DESTINATION share/${PROJECT_NAME}/urdf)
else()
  message(WARNING "找不到 xacro，跳过生成 hw_arm.urdf")
endif()

# meshes/ 是 CAD 导入的 STL（visual/collision 会引用），必须一起安装
install(DIRECTORY urdf srdf config launch rviz docs meshes
  DESTINATION share/${PROJECT_NAME}
)

# ── 测试
#
# test_gripper_dof.py 守的是一条**会导致机械臂掉落**的不变量：
# 夹爪接入后 URDF 变 7 自由度，θ̂（60 个）必须补 10 个 0 才能继续用，
# 否则 computeGravityFromParams 静默返回 0（重力补偿彻底失效）。
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gripper_dof test/test_gripper_dof.py)
  # 阻抗测试的纯分析部分（合成轨迹，不需要真机/ROS）
  set(IMPEDANCE_TEST "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/diagnostics/test_impedance_core.py")
  if(EXISTS "${IMPEDANCE_TEST}")
    ament_add_pytest_test(test_impedance_core "${IMPEDANCE_TEST}")
  endif()
  # 零点标定脚本的关节表必须和硬件/URDF 一致（否则会给错误的电机置零）
  ament_add_pytest_test(test_calibrate_zero_consistency
    test/test_calibrate_zero_consistency.py)
  # 实时关节监视器的渲染逻辑（帧延迟 / 离限位距离算错会把故障看成功）
  ament_add_pytest_test(test_watch_joints_render
    test/test_watch_joints_render.py)
endif()


ament_package()
