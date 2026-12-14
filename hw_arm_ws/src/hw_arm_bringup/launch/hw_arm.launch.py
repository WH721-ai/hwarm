#!/usr/bin/env python3
"""hw_arm 单臂启动（mock / 真机通用）

用法：
    ros2 launch hw_arm_bringup hw_arm.launch.py                        # mock，带 RViz
    ros2 launch hw_arm_bringup hw_arm.launch.py use_fake_hardware:=false can_interface:=can0
    ros2 launch hw_arm_bringup hw_arm.launch.py rviz:=false            # 无 RViz

参数：
    use_fake_hardware  true=用 mock_components（默认），false=用 hw_arm_hardware/HwArmHW
    can_interface      SocketCAN 接口名，默认 can0
    can_fd             是否 CANFD，默认 true
    rviz               是否启动 RViz，默认 true
    controllers        要加载的控制器（逗号分隔），默认 joint_state_broadcaster,hw_arm_controller
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    desc_pkg = get_package_share_directory("hw_arm_description")
    bringup_pkg = get_package_share_directory("hw_arm_bringup")

    xacro_file = os.path.join(desc_pkg, "urdf", "hw_arm.urdf.xacro")
    controllers_file = os.path.join(
        bringup_pkg, "config", "controllers", "hw_arm_controllers.yaml"
    )
    rviz_file = os.path.join(desc_pkg, "rviz", "display.rviz")

    use_fake = LaunchConfiguration("use_fake_hardware").perform(context)
    can_iface = LaunchConfiguration("can_interface").perform(context)
    can_fd = LaunchConfiguration("can_fd").perform(context)
    active_joints = LaunchConfiguration("active_joints").perform(context)
    want_rviz = LaunchConfiguration("rviz").perform(context).lower() in ("true", "1")
    controller_list = [
        c.strip()
        for c in LaunchConfiguration("controllers").perform(context).split(",")
        if c.strip()
    ]

    # 重力补偿 / 拖动示教开关（透传给 xacro）
    gcomp = LaunchConfiguration("gravity_compensation").perform(context)
    gdry = LaunchConfiguration("gravity_dry_run").perform(context)
    zg = LaunchConfiguration("zero_gravity").perform(context)
    gscale = LaunchConfiguration("gravity_scale").perform(context)
    fric_ff = LaunchConfiguration("friction_ff").perform(context)
    fric_eps = LaunchConfiguration("friction_eps").perform(context)
    j3_breakaway = LaunchConfiguration("j3_breakaway").perform(context)
    friction_debug = LaunchConfiguration("friction_debug").perform(context)
    gkd = LaunchConfiguration("zero_gravity_kd").perform(context)
    gkpf = LaunchConfiguration("zero_gravity_kp_floor").perform(context)
    gkde = LaunchConfiguration("zero_gravity_kd_each").perform(context)
    tqmode = LaunchConfiguration("torque_mode").perform(context)
    g_en = LaunchConfiguration("gripper_enabled").perform(context)
    g_id = LaunchConfiguration("gripper_can_id").perform(context)
    g_type = LaunchConfiguration("gripper_motor_type").perform(context)
    g_jn = LaunchConfiguration("gripper_joint_name").perform(context)
    g_dir = LaunchConfiguration("gripper_dir").perform(context)
    g_kp = LaunchConfiguration("gripper_kp").perform(context)
    g_kd = LaunchConfiguration("gripper_kd").perform(context)
    g_tl = LaunchConfiguration("gripper_tau_limit").perform(context)
    g_sl = LaunchConfiguration("gripper_speed_limit").perform(context)
    g_min = LaunchConfiguration("gripper_min").perform(context)
    g_max = LaunchConfiguration("gripper_max").perform(context)
    ikp = LaunchConfiguration("impedance_kp").perform(context)
    ikd = LaunchConfiguration("impedance_kd").perform(context)
    imd = LaunchConfiguration("impedance_max_dev").perform(context)
    gramp = LaunchConfiguration("gravity_ramp_time").perform(context)
    gpath = LaunchConfiguration("gravity_params_path").perform(context)
    # 2026-12-13 修：update_rate 的真源头是 controllers yaml。
    # ROS 2 里参数文件会覆盖命令行的 -p，所以给 ros2_control_node 传
    # `-p update_rate:=250` 是无效的 —— 实测 controller_manager 仍按 yaml 的
    # 125 Hz 跑，而控制器被 -p 设成 250 Hz，于是每次启动都报
    # "controller update rate 250 > controller manager 125"。
    # 现在改成：从 yaml 读真值并统一，保证 manager 和 controllers 一致。
    import yaml as _y
    try:
        with open(controllers_file, encoding="utf-8") as _fh:
            _cf = _y.safe_load(_fh)
        yaml_rate = int(_cf.get("controller_manager", {}).get("ros__parameters", {})
                        .get("update_rate", 0))
    except Exception:
        yaml_rate = 0
    arg_rate = int(LaunchConfiguration("update_rate").perform(context))
    if yaml_rate > 0 and yaml_rate != arg_rate:
        print(f"[hw_arm.launch] WARN update_rate: launch arg={arg_rate} 但 "
              f"{controllers_file} 里是 {yaml_rate}（参数文件优先）。"
              f"实际按 {yaml_rate} Hz 跑，要改就改那个 yaml。")
    update_rate = yaml_rate if yaml_rate > 0 else arg_rate
    gtrim = LaunchConfiguration("gravity_trim").perform(context)
    refresh_pc = LaunchConfiguration("refresh_per_cycle").perform(context)
    rtz = LaunchConfiguration("return_to_zero").perform(context)

    robot_description = ParameterValue(
        Command(
            [
                "xacro ", xacro_file,
                " use_fake_hardware:=", use_fake,
                " can_interface:=", can_iface,
                " can_fd:=", can_fd,
                " active_joints:=", active_joints,
                " gravity_compensation:=", gcomp,
                " gravity_dry_run:=", gdry,
                " zero_gravity:=", zg,
                " gravity_scale:=", gscale,
                " friction_ff:='", fric_ff, "'",
                " friction_eps:=", fric_eps,
                " j3_breakaway:=", j3_breakaway,
                " friction_debug:=", friction_debug,
                " zero_gravity_kd:=", gkd,
                # ⚠️ 这三个值都可能是"6 个空格分隔的数"，必须加引号
                #    否则 xacro 会被拆成多个参数，报
                #    "expected exactly one input file as argument"
                " zero_gravity_kp_floor:='", gkpf, "'",
                " zero_gravity_kd_each:='", gkde, "'",
                " torque_mode:=", tqmode,
                " gripper_enabled:=", g_en, " gripper_can_id:=", g_id,
                " gripper_motor_type:=", g_type, " gripper_joint_name:=", g_jn,
                " gripper_dir:=", g_dir, " gripper_kp:=", g_kp, " gripper_kd:=", g_kd,
                " gripper_tau_limit:=", g_tl, " gripper_speed_limit:=", g_sl,
                " gripper_min:='", g_min, "'", " gripper_max:='", g_max, "'",
                # 可能是 6 个空格分隔的数，必须加引号（同 kp_floor）
                " impedance_kp:='", ikp, "'",
                " impedance_kd:='", ikd, "'",
                " impedance_max_dev:='", imd, "'",
                " gravity_ramp_time:=", gramp,
                " gravity_params_path:=", gpath,
                # ⚠️ 值里有空格，必须加引号 —— 否则 xacro 会把
                #    "0 0 0 0 0 0" 拆成 6 个参数，报
                #    "expected exactly one input file as argument"
                " gravity_trim:='", gtrim, "'",
                " refresh_per_cycle:=", refresh_pc,
                " return_to_zero:=", rtz,
            ]
        ),
        value_type=str,
    )

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            parameters=[{"robot_description": robot_description}, controllers_file],
            # 注意：不要在这里传 -p update_rate —— 参数文件优先，传了也无效。
        ),
    ]

    # 逐个 spawn 控制器（顺序执行，jsb 先起）
    for name in controller_list:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[name, "--controller-manager", "/controller_manager"],
                output="screen",
            )
        )

    if want_rviz:
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_file],
                output="screen",
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_fake_hardware", default_value="true"),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument(
                "can_fd",
                default_value="false",
                description="达妙电机只认经典 CAN 帧；接口也必须 fd off"),
            DeclareLaunchArgument("active_joints", default_value="1,2,3,4,5,6"),
        # ── 重力补偿 / 拖动示教（C-04 / C-05）
        DeclareLaunchArgument(
            "gravity_compensation", default_value="false",
            description="启用重力前馈 tau_ff = g(q)（kp 照常，机械臂变'轻'但仍然是硬的）"),
        DeclareLaunchArgument(
            "gravity_dry_run", default_value="true",
            description="只算 tau_ff 不施加（阶段 1 用）"),
        DeclareLaunchArgument(
            "zero_gravity", default_value="false",
            description="零重力拖动示教：kp=0 + tau_ff=g(q) + kd 阻尼。"
                        "此时**不要**启动轨迹控制器"),
        DeclareLaunchArgument(
            "gravity_params_path", default_value="",
            description="gravity_id_cli 产出的 theta YAML；空 = 用 URDF 标称惯性参数"),
        # 2026-12-13 真机标定结果（algo/data/gravity_tuned_2026-12-13.yaml）
        # 用 URDF 标称参数 + 这两个旋钮：独立复核 RMS 0.275 -> 0.146 N·m
        DeclareLaunchArgument(
            "gravity_scale", default_value="1.29",
            description="重力前馈的整体缩放。URDF 标称的重力矩系统性偏小 30~50%，"
                        "1.29 是 2026-12-13 真机 6 位形标定出来的（三次独立估计 1.29/1.42/1.49）"),
        DeclareLaunchArgument(
            "update_rate", default_value="250",
            description="控制环频率 Hz。**USB-CAN 吞吐有限，250 Hz 时总线已接近饱和**"
                        "（6 电机 × 250 Hz × 3 类帧 ≈ 3500 fps，实测上限约 3000 fps），"
                        "表现为偶发 4~6 ms 的 read/write 卡顿。"
                        "零重力拖拽建议 125，对 8 ms 的力矩刷新完全够用"),
        DeclareLaunchArgument("zero_gravity_kd", default_value="1.0"),
        DeclareLaunchArgument("zero_gravity_kp_floor", default_value="0.0"),
        DeclareLaunchArgument("zero_gravity_kd_each", default_value=""),
        DeclareLaunchArgument("torque_mode", default_value="false"),

        # ── 夹爪（第 7 台电机，CAN 0x07）
        #    默认关；打开后硬件会注册夹爪并导出 gripper_joint 的接口
        DeclareLaunchArgument("gripper_enabled", default_value="false"),
        DeclareLaunchArgument("gripper_can_id", default_value="7"),
        DeclareLaunchArgument("gripper_motor_type", default_value="DM4310"),
        DeclareLaunchArgument("gripper_joint_name", default_value="gripper_joint"),
        DeclareLaunchArgument("gripper_dir", default_value="1.0"),
        DeclareLaunchArgument("gripper_kp", default_value="20.0"),
        DeclareLaunchArgument("gripper_kd", default_value="0.5"),
        DeclareLaunchArgument("gripper_tau_limit", default_value="3.0"),
        DeclareLaunchArgument("gripper_speed_limit", default_value="2.0"),
        DeclareLaunchArgument("gripper_min", default_value=""),
        DeclareLaunchArgument("gripper_max", default_value=""),
        DeclareLaunchArgument(
            "impedance_kp", default_value="",
            description="关节阻抗刚度 N·m/rad，1 或 6 个值；空=内置默认 '15 20 15 4 2 2'"),
        DeclareLaunchArgument(
            "impedance_kd", default_value="",
            description="关节阻抗阻尼 N·m·s/rad（MIT 上限 5）；空=内置默认 '1.3 1.4 1.0 0.5 0.3 0.3'"),
        DeclareLaunchArgument(
            "impedance_max_dev", default_value="",
            description="弹簧目标最多偏离实测多少 rad（弹簧力矩上限 = kp·max_dev）；空=0.35"),
        DeclareLaunchArgument(
            "friction_ff", default_value="0 0 0.9 0 0 0",
            description="库仑摩擦前馈 N·m（6 个数或 1 个）。用**命令速度**做 tanh，"
                        "静止时输出 0，不影响静止精度。默认只给 joint3 0.9 N·m，"
                        "全 0 = 关闭。"),
        DeclareLaunchArgument("j3_breakaway", default_value="false",
                              description="开启 J3 低速粘住时的有限起动补偿"),
        DeclareLaunchArgument("friction_debug", default_value="false",
                              description="在硬件日志记录 J3 摩擦分量及关节力矩命令"),
        DeclareLaunchArgument(
            "friction_eps", default_value="0.01",
            description="摩擦前馈 tanh 斜率 rad/s。**必须小**（0.01 约在 0.57 °/s 饱和）；"
                        "太大会把低速补偿削掉（实测 eps=0.1 时 1.8 °/s 只有 30%）。"),
        DeclareLaunchArgument(
            "refresh_per_cycle", default_value="2",
            description="每控制周期向几台电机发 refresh 帧（0~16，轮转覆盖）。"
                        "0 = 完全不发（依赖电机自动上报）。"
                        "⚠️ 原来这个参数没接到 launch，传了也不生效；2026-12-14 补上。"),
        DeclareLaunchArgument(
            "gravity_trim", default_value="0.306 -1.179 0.076 0.026 -0.136 0.002",
            description="恒定力矩偏置修正 N·m，逐轴。抵消电流零点温漂/线缆张力等"
                        "随运行状态漂移的量（辨识拟合不进去）。"
                        "默认值来自 2026-12-13 真机标定，J3 根据 2026-12-14 跟踪测试更新。"
                        "⚠️ joint1 那一项会随线束拉扯漂（实测 0.05~0.24），不必强求。"),
        DeclareLaunchArgument(
            "return_to_zero", default_value="true",
            description="上电自动回零。位置控制下是安全位形；"
                        "但零重力调试时**必须关掉**，因为零位是结构托住、补偿误差最大的地方"),
        DeclareLaunchArgument("gravity_ramp_time", default_value="3.0",
                              description="激活后重力从 0 升到满额的时间 s"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "controllers",
                default_value="joint_state_broadcaster,hw_arm_controller",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
