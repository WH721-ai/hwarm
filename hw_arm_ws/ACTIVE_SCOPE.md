# 活跃范围 / 冻结清单

> **这份文件是给读代码的 agent（OpenRUA / Claude Code / Codex）和后来的人看的。**
>
> 冻结 ≠ 停用。冻结的意思是「**不要再改**」，代码照常运行。
> 判断一个文件能不能动，先看它源码开头的头注释：
> `❄️ FROZEN` 就跳过，`✅ ACTIVE` 才可以改。

最后更新：2026-12-04

---

## 一、当前活跃范围（只有这三块）

| # | 模块 | 主要文件 |
|---|---|---|
| **①** | **位置控制规划** | `kinematics.cpp`（FK / 雅可比 / IK）<br>`ik_selection.cpp`（多解筛选）<br>`model.cpp`（含 `lock_joints`）<br>`goto_pose.py` / `goto_xyz.py` / `jog.py` |
| **②** | **关节空间阻抗** | `hw_arm_hardware` 里的 `zero_gravity_kp_floor` + `zero_gravity_kd_each` + `set_impedance` 服务 |
| **③** | **碰撞检查** | `collision_model.cpp`（URDF → 凸包）<br>`collision_robot.cpp`（GJK 自碰撞，9~15 µs）<br>`collision_world.cpp`（桌面平面）<br>`ik_selection` 的碰撞回调 |

**这三块之外的东西，一律按「完成态」对待。**

---

## 二、冻结清单

| 文件 | 冻结原因 | 现状 |
|---|---|---|
| `gravity.cpp`<br>`gravity.hpp` | 重力补偿已辨识完成、调参收敛 | **仍在运行** —— 关节空间阻抗依赖它的 g(q) 做前馈 |
| `gravity_identify.cpp`<br>`gravity_identify.hpp` | 静态辨识已完成（77 样本 / θ̂ 60 参 / RMS 0.403 N·m）。再提升要外部力矩参考（六维力传感器），不是算法问题 | 离线工具，不参与实时控制 |
| `cartesian_trajectory.cpp`<br>`cartesian_trajectory.hpp` | **RMRC 笛卡尔直线**，暂无需求 | **未被任何控制器调用**。将来要做，先解决手腕奇异点的关节跳变（审计 K6：最大步长 0.747 rad） |
| `cartesian_impedance.cpp`<br>`cartesian_impedance.hpp`<br>`hw_arm_controllers/*` | **笛卡尔阻抗已被关节空间阻抗替代** | **未被激活**。数学实现完整、单测 12/12 通过，但在实物上不可用 |

### 为什么笛卡尔阻抗被替代（这条别重复踩）

```
Cartesian 阻抗的关节力矩 = Jᵀ·(K·e − D·v)
        ↓
模型误差 e_joint 经 J⁻ᵀ 反算成等效笛卡尔力
        ↓
q2=30° / q3=25° 处 cond(J) = 231  →  等效 25 N
        ↓
K = 400 N/m 时稳态偏差 = 25/400 = **6 cm**（真机实测不可用）
```

**关节空间阻抗没有这个放大：误差 = e/kp，1:1。**

---

## 三、夹爪（CAN 0x07）的边界

**夹爪电机不参与机械臂的任何位姿控制与动力学。**

| 机制 | 实现 |
|---|---|
| URDF 里 `gripper_joint` 默认 `fixed`（6 自由度）；启用时变 `revolute`（7 自由度） | `hw_arm_gripper.xacro` 的 `motor_joint` 参数 |
| **算法层永远看到 6 自由度** | `hw_arm_algorithms::LoadOptions::lock_joints = {"gripper_joint"}`，`RobotModel` 用 `buildReducedModel` 锁住 |
| 夹爪连杆质量 = 0 | `gripper_motor_link` 没有 `<inertial>` |
| 不参与重力/阻抗/碰撞 | 锁住后 `nv()==6`、`θ̂` 仍是 60 个 |

**回归测试：** `hw_arm_description/test/test_gripper_dof.py`（5 条不变量）。

标定值（`hw_arm_description/config/gripper_calibration.yaml`）：

```
q_min_rad = -0.00515   (≈0°，全闭)
q_max_rad = +1.47078   (≈84.3°，全开)
```

---

## 四、给 agent 的操作建议

1. **要改运动学/规划** → 先跑 `build/hw_arm_algorithms/kinematics_audit`，改完再跑一遍对比。
2. **要改夹爪** → 先读 `test_gripper_dof.py` 的 5 条不变量，别让夹爪混进动力学。
3. **碰到 `❄️ FROZEN` 的文件** → 跳过。需要它的能力就在上层调用，别改它。
4. **不要引入新的「静默 fallback」** —— 这个项目已经踩过两次：
   - `gravity.cpp` 在维度不匹配时**静默返回全 0**（重力补偿失效，机械臂会掉）
   - `xacro` 里用双引号给空默认值会破坏 XML 解析
   宁可直接报错。

---

## 五、测试

| 命令 | 覆盖 |
|---|---|
| `colcon test` | 115 项，含运动学审计、夹爪自由度、阻抗数学 |
| `build/hw_arm_algorithms/kinematics_audit --urdf <urdf>` | FK/J/IK 精度、收敛率、奇异点连续性 |
| `build/hw_arm_algorithms/collision_bench` | 自碰撞耗时 |
| `ros2 run hw_arm_vision check_camera.py` | D435 USB 带宽、流帧率、内参 |
