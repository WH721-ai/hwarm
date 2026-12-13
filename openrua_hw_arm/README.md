# OpenRUA × hw_arm 集成评估与落地方案

> ### 📍 这个目录是什么
>
> 这是 **hw_arm 对 OpenRUA 的适配层**，不是 OpenRUA 本身。
>
> ```
>   ../openRUA/            <- 上游纯净 clone（不入库，版本钉在 ../OPENRUA_COMMIT）
>   ../openrua_hw_arm/     <- 本目录：我们的适配（入库）
> ```
>
> **铁律：不要改 `../openRUA/` 里的任何东西** —— 那边的 `git status` 必须永远干净，
> 否则出问题时分不清是上游的锅还是我们的锅。
> 完整说明见 `../docs/OPENRUA_LAYOUT.md`。

> 评估对象：`../openRUA`（OpenRUA **v0.33.3**，Apache-2.0，arXiv 2610.02459，版本钉在 `../OPENRUA_COMMIT`）
> 目标工程：本仓库（`hw_arm`，ROS 2 Jazzy + ros2_control + Pinocchio）
> 本目录是**新增**的，不修改 hw_arm 现有任何文件。
>
> **当前状态（2026-12-06）**：夹爪已可驱动（CAN 0x07 + `GripperActionController`），
> 两路相机驱动、相机安装 xacro、手眼标定工具已在 `hw_arm_vision` 就位；但
> **相机还没进主 URDF**（TF 里没有 `d435_*` / `overhead_optical_frame`）、
> **手眼还没实标**、MoveIt 仍未接。下面 §4 里"夹爪固定"描述的是 2026-12-04
> 评估当时的状态，profile 已按现在的情况更新。

---

## 0. 结论（TL;DR）

1. **能集成，而且是配置级集成**：hw_arm 已经是标准 ros2_control 图
   （`/joint_states` + `/hw_arm_controller/follow_joint_trajectory` + URDF），
   正好是 OpenRUA 需要的全部接口。写一份 `robot.yaml` 就能让 Claude Code /
   Codex 通过 ROS 2 操作这台臂，**不用改 hw_arm 源码**。
   本目录里的两份 profile 已用 OpenRUA 0.33.1 的 schema 实际校验通过（§3）。
2. **OpenRUA 不是控制算法库，也不是 VLA**：它不参与插值、重力补偿、动力学、
   限位判定；这些仍然是 hw_arm 的 `hw_arm_algorithms` + ros2_control 在做。
   它做的是"把机器人变成一个 coding project"，让 agent 自己写代码去感知/动作/验证。
3. **"能跑"和"好用"之间还有三个缺口**：
   相机还没进主 URDF、手眼未标定（C-21）；没有 MoveIt/IK 服务（C-30）；
   碰撞检查有算法但没接进执行链（C-36）。夹爪在 2026-12-04 后已可驱动。
   缺口不挡第一阶段，但决定了 agent 能做什么任务。
4. **最大的风险不是技术，而是安全规则**：`docs/TODO.md` 明确"上真机的命令由用户本人发出"，
   而 OpenRUA 的默认行为是 agent 全权执行。方案是：mock 先行 →
   交互式会话 + `--permissions default`（每次需批准的操作用原生询问）→
   真机驱动由人启动（`launch: null`）→ 急停 + 人工确认闸。
5. **建议的下一步**：先只做第一阶段（全 mock + 真 D435），
   1–2 小时就能看到 agent 读图、发轨迹、写 notes；确认行为后再谈真机。

---

## 1. OpenRUA 是什么

### 1.1 定位

一个 **robot-use agent（RUA）运行框架**：把现成的编码 agent（Claude Code、Codex、
Kimi Code、ZCode）接到机器人的**原生 ROS 2 接口**上，让 agent 像改一个项目那样
操作机器人——看传感器、写程序、执行、看反馈、继续。

论文的说法是 "Robot-Use Agents Are Zero-Shot Visuomotor Policies"：
**策略不是训练出来的，而是 agent 现场写出来的代码**。它不加载任何 VLA 权重。

### 1.2 一次会话里发生什么

```
你（终端 / 浏览器）
  │  聊天、追加指令、Esc 停 agent
  ▼
OpenRUA 服务（本机进程）
  ├── 机器人后端  backend.kind = real
  │     · launch 非空 → 在主机上起驱动（SIGINT/SIGTERM 停），等 ROS 图可见
  │     · launch 为空 → 直接加入一个已经存在的 ROS 图，不拥有、不停它
  │     · 启动前跑 startup_checks（主机命令，失败就停并给出 fix）
  │
  └── 沙箱容器（ros:jazzy + agent CLI），--network host 看同一张 DDS 图
        · 项目目录挂到 /workspace（可写，会话结束后保留）
        · 机器人材料只读挂到 /robot：README、docs、tools、machine.yaml
        · 没有 /dev 权限、没有 CAN → agent 只能走 ROS 2
  ▼
编码 agent（Claude Code / Codex）在容器里：
  读 /robot/machine.yaml  →  ros2 topic list / action list  →  写 rclpy 程序
  → 存图/存点云到 /workspace  →  自己读图  →  改代码  →  再执行
```

`machine.yaml` 是 OpenRUA 从 `robot.yaml` **生成**给 agent 的"机器索引"：
端口名、消息类型、关节顺序、限位、frame、相机话题、以及你写的 `notes`。
agent 被告知"以活的 ROS 图为准"，发现不一致就写 `machine-discrepancies.yaml`。

### 1.3 常用命令

| 命令 | 作用 |
|---|---|
| `openrua --robot ./openrua_hw_arm/robot.mock.yaml` | 开共享聊天会话（终端 / `--gui` 浏览器） |
| `openrua connect --dir openrua` | 让 agent 自己把机器人接进来、写 `robot.yaml`（带检核） |
| `openrua probe --host` | 从当前 ROS 图**草拟** profile（可当 `robot.yaml` 起点） |
| `openrua doctor ./openrua_hw_arm/robot.yaml` | 检查镜像/登录/startup_checks/profile 是否可加载 |
| `openrua agent --robot ... --task "..."` | 进 agent 自己的终端（原生 CLI） |
| `openrua exec ...` / `openrua bench ...` | 批量跑一个任务并记录（**真机不要用**，见 §4.1） |
| `openrua build sandbox --robot ...` | 构建带 `sandbox_install` 的沙箱镜像 |

### 1.4 它不提供什么

- **不提供控制/规划/动力学算法**：轨迹跟踪仍是 JTC，重力补偿仍是 hw_arm。
- **不提供安全层**：限位靠 URDF，碰撞检测（hw_arm 也没有）它不做；
  Esc 停的是 agent，**已经发出去的动作不会停**。
- **不做真机自动评分**：真机 `exec` 结束会问人成功与否；`bench` 主要面向仿真 benchmark。
  （两者都是批量模式，会绕开权限询问，见 §4.1，所以真机不用它们。）
- **不隔离物理世界**：沙箱隔离的是文件和网络，不隔离电机。

---

## 2. 与 hw_arm 的接口对照

| OpenRUA 概念 | hw_arm 现状 | 结论 |
|---|---|---|
| `ports.trajectory`（FollowJointTrajectory） | `/hw_arm_controller/follow_joint_trajectory`（JTC，position 接口） | ✅ 直接可用 |
| `kind: joint_state` | `joint_state_broadcaster` → `/joint_states` | ✅ |
| `arm.joints` + `limits_rad` | `hw_arm_description/config/joint/joint_limits.yaml`（真机标定值） | ✅ 已抄进 profile |
| `frames` | URDF：`world` →(fixed, z+0.03, rx180°)→ `base_link` → … → `tool0` → `gr_tcp` | ✅ world/base/hand 齐全 |
| `hand.tcp_offset_m` | `gr_tcp` 就在 tool0 沿 +z 0.100 m 的指尖点 | ✅ 偏置 0 |
| `ports.gripper` | 夹爪是 **fixed joint**（q=0 闭合），无驱动 | ❌ C-37；profile 里不声明 |
| `ports.twist`（TwistStamped 速度端口） | 笛卡尔阻抗控制器订阅的是 `PoseStamped`（`~/target`），不是 Twist | ❌ 暂不声明 |
| `planning.moveit` + `ik_service` | 未接 MoveIt（`moveit_core` 等装了，但缺 ompl/simple_controller_manager） | ❌ C-30 |
| `cameras.list` | D435 已插（`lsusb 8086:0b07`），`ros2-jazzy-realsense2-camera` 已装；URDF 里**没有**相机 | ⚠️ 能出图，但无 TF/手眼 |
| `backend.startup_checks` | 可写成 `ros2 control list_controllers` + 相机话题 + 人工急停确认 | ✅ |
| `backend.launch` | `ros2 launch hw_arm_bringup hw_arm.launch.py ...`（可包相机） | ✅ mock 用；真机交给人的 |
| `backend.sandbox_install` | 沙箱加 `ros-jazzy-pinocchio`，与 hw_arm_algorithms 同源 | ✅ 已写进 profile |
| 沙箱里的设备访问 | 普通会话**没有** `/dev`、没有 CAN（只有 connect 会话有只读 `/host/dev`） | ✅ 天然挡住底层操作 |

---

## 3. 本轮已核验的事实（以及没做什么）

**核验方式**：只读源码 + 用 OpenRUA 的 pydantic schema 实际加载 profile。
**没有执行任何启动、使能、运动、控制器切换命令**（遵守 `docs/TODO.md` 的协作规则）。

- `robot.mock.yaml` / `robot.yaml` 通过 `openrua.config.loader.load_robot()` +
  `compose()` + `normalize_arms()`；生成的 `machine.yaml` 里
  `actuators = [joint_trajectory]`、`sensors = [joint_state, camera]`、
  关节名/限位/frame/相机话题全部正确展开。
- 相机类型文件按 realsense 实际话题解析：
  `/camera/color/image_raw`、`/camera/color/camera_info`、
  `/camera/aligned_depth_to_color/image_raw`。
  （注意驱动默认 `camera_namespace='camera'` 且 `camera_name='camera'`，
  不显式 `camera_namespace:=''` 会得到 `/camera/camera/...`。）
- 用 xacro 展开 hw_arm URDF 核对：13 个 link、6 个 revolute 关节，
  `joint2..joint6` 限位与 `joint_limits.yaml` 一致，`gr_tcp` 固定在 tool0 +z 0.100 m。
- 运行环境：Docker 29.1.3、`/opt/ros/jazzy`、`ros-jazzy-realsense2-camera 4.59.1`、
  `ros-jazzy-pinocchio 4.1.0`（C++ 与 Python）、D435 已插；`~/.claude`、`~/.codex` 存在
  （是否已登录需 `openrua login` 确认）。
- MoveIt 侧：`moveit_core/kinematics/msgs/ros_move_group/ros_planning*` 已装，
  **缺** `moveit_planners_ompl`、`moveit_simple_controller_manager`、`moveit_configs_utils`
  ——与 TODO C-30 的"前置条件"一致。

---

## 4. 缺口与风险（按影响排序）

### 4.1 安全规则和 OpenRUA 的默认行为冲突（最重要）

`docs/TODO.md` 的规则是"所有上真机的命令由用户本人发出"，而 OpenRUA 的默认形态是
**agent 自己执行**。可用的约束手段（都已确认存在）：

| 手段 | 效果 |
|---|---|
| `--permissions default` | 需要批准的操作用 agent 原生权限询问，**问题会出现在对话里**，你逐条确认 |
| 交互式会话 | `openrua` / `openrua agent`；**不要**用 `openrua exec` / `bench`（批量模式带 `--dangerously-skip-permissions`） |
| `launch: null` | 驱动由人起，OpenRUA 只加入图，不会停它；也不会替你上电/使能 |
| `startup_checks` | 每次会话前在主机上跑；失败就不启动。可以放"控制器 active""相机话题在""急停已确认" |
| 沙箱无设备 | agent 碰不到 CAN / USB，只能走 ROS 2 端口 |
| 项目挂载可写 | 反过来是风险：agent 能改 hw_arm 源码、能 `colcon build`、能写脏 build/。用 git 分支 + 事后 diff |

> 结论：真机阶段**不要**把"起驱动 + 使能 + 零重力 + 标定"交给 agent；
> 把这三件事写进 profile 的 `notes` 和 `startup_checks`，让它知道这些只能找人。

### 4.2 视觉闭环不完整

D435 能出图，但：URDF 里没有相机 link（`hw_arm_sensor.xacro` 是空的），
手眼标定没做（C-21），所以**像素 → 基座坐标不可信**。
agent 能做"看图描述 / 找物体 / 判断有没有到位"，但做不了"按像素抓取"。
缓解：先固定安装（`mount: fixed`）+ 人工量一下外参；抓取前补 C-21。

### 4.3 没有规划与碰撞检测

没有 MoveIt、没有 IK 服务、hw_arm 自己也只有限位/奇异检查（C-30/C-36）。
agent 只能发关节目标；它自己在沙箱里用 Pinocchio/PyKDL 算 IK 是可行的
（profile 已装 Pinocchio），但**解的质量、避障、路径不穿奇异都没有保证**。
缓解：先做 C-30（hw_arm 的估计是半天到一天），profile 改成 `planning.moveit: true`
之后 OpenRUA 自带的 `ik_move.py` 就能用；或者给 hw_arm 加一个 IK 服务。

### 4.4 夹爪不可驱动（C-37）

固定 q=0 的夹爪意味着 agent 能"到位置、能看、能推"，但**不能抓**。
OpenRUA 支持无夹爪的机器（`gripper: null`），所以不挡集成，只限制任务类型。

### 4.5 运动学/时序的硬约束

- 125 Hz 控制环、USB-CAN 已用约 75% 带宽：不要再加第二个高频客户端。
- JTC 容差：轨迹 0.09 rad、终点 0.05 rad、`stopped_velocity` 0.02 rad/s、`goal_time` 1 s。
  **返回 SUCCEEDED ≠ 视觉上到位**，agent 必须自己用 `/joint_states` + 相机复核。
- joint2/joint3 的 0 位贴着下限（-0.0366 / -0.0244），joint4 正向只有 32°，
  joint6 无结构限位（±2π；编码器 ±12.5 rad 以上会绕回）——这些已写进 `notes`。

### 4.6 工程/运维成本

- 首次要构建沙箱镜像（拉 `ros:jazzy` + apt 包），网络与磁盘要够；`openrua doctor` 会报。
- 项目目录 = 整个 `hw_arm`（含 2.5 GB `build/`、`install/`），挂载本身不影响，
  但 agent 可能在其中编译/改文件。
- 运行会话会在仓库根创建 `AGENTS.md`（追加 OpenRUA 的项目指引），
  并把 `.openrua/runs/`、`.openrua/connect/`、`.openrua/*.lock` 加进 `.gitignore`。

---

## 5. 分阶段落地方案

### Phase 0 — 安装与登录（~30 min，其中镜像构建可能 10–20 min）

```bash
pip install -U openrua              # 当前 PyPI 0.33.3；本地仓库是 0.33.1
openrua login claude-code           # 或 codex；浏览器授权后回填 code
openrua doctor ./openrua_hw_arm/robot.mock.yaml
openrua build sandbox --robot ./openrua_hw_arm/robot.mock.yaml   # 带 Pinocchio 的沙箱
```

### Phase 1 — 全 mock（假关节 + 真 D435）：**建议的第一场**

```bash
cd /home/linux/hw_arm
openrua --robot ./openrua_hw_arm/robot.mock.yaml --ros-domain 0 --permissions default \
  --task "先只观察，不要动：把 /camera 的彩色图存到 observations/，读 /joint_states，报告工作空间和坐标系。"
```

验收：agent 能读到 `machine.yaml`、能抓图、能写文件；`use_fake_hardware:=true`
下**没有 CAN 访问**，D435 是真图。让它在 mock 上把"看图 → 发轨迹 → 复核"跑通，
再开始写 hw_arm 专属的规程/notes。

> 也可以让 agent 自己接：`openrua connect --dir openrua`。它会自己探图、写 profile、
> 起停机器人两次做核对。**真机不要用它做 robot 检核**（会自己起停机械臂）；
> mock 上用它反而很合适。

### Phase 2 — mock 上的安全演练（~1 h）

- 让 agent 做"小幅关节运动 + 每段后读误差 + 存图核对"，观察它是否会：
  超限位、把 duration 设太短、忘记复核、尝试改控制器/启动零重力。
- 把观察到的失败模式写进 `openrua/AGENTS.md`（或仓库根 `AGENTS.md`）作为硬规则。

### Phase 3 — 真机（人起驱动，agent 只发动作）

```bash
# ① 你本人起机械臂（急停在手），再起相机
ros2 launch hw_arm_bringup hw_arm.launch.py \
  use_fake_hardware:=false can_interface:=can0 rviz:=false
ros2 launch realsense2_camera rs_launch.py camera_namespace:='' align_depth.enable:=true

# ② 再开 OpenRUA（launch 为空 = 只加入，不停你的驱动）
HW_ARM_ESTOP_ACK=1 openrua --robot ./openrua_hw_arm/robot.yaml --ros-domain 0 --permissions default
```

从"单个关节 ±5° + 5 s"开始；每次动作前自己确认目标在限位内、不在奇异附近；
每次动作后看 `/joint_states` 和相机。`openrua exec` / `bench` 真机禁用。

### Phase 4 — 补能力（按性价比排序）

| 顺序 | 做什么 | 为什么 |
|---|---|---|
| 1 | **C-30 MoveIt 2**（补 ompl、simple_controller_manager，建 `hw_arm_moveit_config`） | OpenRUA 的 `planning.moveit` / `ik_move.py` 直接可用；顺带拿到避障 |
| 2 | **相机进 URDF + C-21 手眼** | 像素→基座可信后，`px2world.py` 和抓取类任务才有意义 |
| 3 | **C-37 夹爪进 URDF + 驱动** | 声明 `ports.gripper`（GripperCommand），才能真抓 |
| 4 | 把 `hw_arm_algorithms` 暴露成服务或沙箱 overlay | agent 复用 `selectBestIK`/碰撞模型，而不是自己写 IK |
| 5 | 写 `openrua/AGENTS.md`：允许的动作集、禁改的文件、禁用的模式 | 把 §4.1 的规则固化成 agent 的项目指令 |

### Phase 5 — 记录与沉淀（可选）

- `openrua exec` 只在**仿真/mock**上用来记录单任务（会绕过权限）；
- `openrua skills review` 可以把成功会话沉淀成可复用技能；
- 与 `mini_manip_bt`（C-41）不是替代关系：BT 适合固定流程与安全监控，
  OpenRUA 适合开放式任务；长期可以让 agent 生成/调用 BT。

---

## 6. 本目录文件

| 文件 | 用途 |
|---|---|
| `robot.mock.yaml` | **第一阶段**：假硬件 + 真 D435，OpenRUA 自己起停 |
| `robot.yaml` | **真机**：`launch: null`，驱动由人起；启动检查 + 急停确认闸 |
| `cameras/d435.yaml` | D435 相机类型（color/info/aligned depth） |
| `driver/mock.launch.py` | mock 的合并 launch：hw_arm 假硬件 + realsense |
| `README.md` | 本文件 |

两份 profile 的 `notes` 是**写给 agent 的事实**（它会进 `machine.yaml`）：
关节限位特性、JTC 容差、无碰撞检测、夹爪不可驱动、相机未标定、
以及"真机操作只能由人做"的边界。

---

## 7. 与现有 TODO 的对应 / 待决问题

对应：C-21（手眼）、C-30（MoveIt）、C-36（碰撞）、C-37（夹爪）、
C-41（BT 决策层，互补）、C-42（D435 视觉抓取，OpenRUA 可作为其中的"高层策略"）。
建议新增一条 `C-43 OpenRUA 集成`：Phase 1/2 落地后把结论写回 `docs/TODO.md`。

待你决定：

1. agent 用 **Claude Code** 还是 **Codex**？（两者都支持，权限模式命名不同）
2. 真机是否接受"agent 发动作 + 你逐条批准"？还是只在 mock 上玩？
3. 相机是**固定安装**还是**腕装**？（决定 `mount` 与手眼标定的做法）
4. 用仓库根做项目（agent 能读全部源码，但也能改）还是在 git 分支 / 独立 clone 上做？
5. 本目录是否提交进仓库？`openrua connect` 还会创建 `AGENTS.md`、改 `.gitignore`。

---

## 附：想自己读源码

- 真机后端：`openrua/robot/real/up.py`（起停、等图）、`down.py`（SIGINT→SIGTERM→SIGKILL）
- 配置 schema：`openrua/config/schema.py`（`Machine`、`RealBackend`、`Ports`、`Cameras`、`Notes`）
- 工作区与 `machine.yaml`：`openrua/sandbox/workspace.py`、`openrua/sandbox/project.py`
- agent 权限模式：`openrua/plugins/agents/claude_code.py`、`claude_conversation.py`
- 面向 agent 的文档与工具：`openrua/sandbox/workspace/{README.md,docs/,tools/}`
- 真机接入流程：`docs/your-own-robot.md`、`docs/connect.md`
