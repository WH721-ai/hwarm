# 机械臂运动"一顿一顿"排查报告

> 日期：2026-12-14　平台：ubuntu + ROS 2 Jazzy + ros2_control + DM 电机（can0）
> 记录：AI 助手（只做代码修改与离线数据分析；所有真机操作由用户执行）

**阅读约定：第一、二部分是事实（脚本 + 原始数据），第三部分是参考意见，不是事实。**

---

# 第一部分　事实：测试所用的脚本

所有脚本都在 `hw_arm_ws/src/hw_arm_description/scripts/`，通过 `$HW_ARM_SCRIPTS` 访问。
环境变量由 `env.sh` 提供。

| 脚本 | 用途 | 是否动机械臂 |
|---|---|---|
| `arm_up.sh` | 清残留进程 → 起 launch → **核对真的加载了真机插件** → 报 update_rate | 是（使能电机） |
| `cartesian_pose_tool.py` | 终端敲末端位姿 → IK → 走位姿；后台记录 `/joint_states` 到 CSV；到位打印误差分解 | 是 |
| `arm_monitor.py` | 同时记录 `/joint_states`、`/hw_arm_controller/controller_state`、CAN 统计 | 否（只监听） |
| `gravity_tune.py` | 走 6 个位形、成对抖动采样、拟合 `gravity_scale`/`gravity_trim` | 是 |
| `gravity_verify.py` | 走若干位形核对重力模型残差 | 是 |

另外用到系统工具：

| 工具 | 用途 |
|---|---|
| `candump -ta can0` | 抓 CAN 帧的绝对时间戳 |
| `ip -s link show can0` | CAN 的 error/dropped 计数（`arm_monitor.py` 内部每 2 s 采一次） |

**启动命令（各轮通用）：**

```bash
source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

# 方式 A：一键（JTC + 已标定的重力参数）
$HW_ARM_SCRIPTS/arm_up.sh

# 方式 B：手工（可传 refresh_per_cycle 等 launch 参数）
ros2 launch hw_arm_bringup hw_arm.launch.py \
    use_fake_hardware:=false can_interface:=can0 rviz:=false \
    controllers:=joint_state_broadcaster,hw_arm_controller \
    gravity_compensation:=true gravity_dry_run:=false
```

**测速对比用的命令：**

```bash
python3 $HW_ARM_SCRIPTS/cartesian_pose_tool.py --max-speed 30
#   进去敲：home / 100 80 300 100 20 150 / quit
python3 $HW_ARM_SCRIPTS/cartesian_pose_tool.py --max-speed 3
#   进去敲同样三条
```

**CAN 抓帧 + 分析：**

```bash
timeout 15 candump -ta can0 > /tmp/can_frames.txt     # 另开终端在 15 s 内走去运动

python3 - <<'PY'
import re, numpy as np
ts=[float(m.group(1)) for ln in open('/tmp/can_frames.txt')
    if (m:=re.match(r'\s*\(\s*([\d.]+)\)', ln))]
ts=np.array(ts); d=np.diff(ts)*1000
print(f"帧数 {len(ts)} 时长 {ts[-1]-ts[0]:.2f}s")
print(f"中位 {np.median(d):.3f} ms  p1/p99 {np.percentile(d,1):.3f}/{np.percentile(d,99):.3f}  std {d.std():.3f}")
PY
```

---

# 第二部分　事实：实际测试产生的数据

## 2.1 各轮改动与现象（用户反馈为准）

| 轮次 | 命令生成方式 | 控制链 | 用户反馈 |
|---|---|---|---|
| 1 | 100 Hz 流式 position | `hw_arm_forward_position_controller` | 顿 |
| 2 | 250 Hz 流式 + 后台 spinner + 消起点台阶 | 同上 | 略好，仍顿 |
| 3 | 同上（微调） | 同上 | 仍顿 |
| 4 | JTC 单路点（splines） | `hw_arm_controller`（JTC） | 仍顿；但位置**可重复性**大幅提升 |
| 5 | JTC + `velocity` 前馈 | JTC | 仍顿 |
| 6 | JTC + 两点轨迹（起点=上一条命令） | JTC | 仍顿；参考台阶 3→1 |
| 7 | `refresh_per_cycle:=0` | JTC | 仍顿 |
| 8 | **速度对比：30 °/s vs 3 °/s** | JTC | **30 的顿明显小于 3** |

## 2.2 监听数据：第 5 轮

文件：`/tmp/arm_monitor_20261214_004640.csv`

```
① 到达节奏
   来源                    样本    中位间隔    p1/p99        最大       std
   /joint_states          9042   8.00 ms  7.46/8.54    9.05 ms   0.215 ms
   JTC controller_state   9042   8.00 ms  7.58/8.42    9.99 ms   0.182 ms
   dynamic_joint_states      0   （未发布）

② JTC 参考轨迹（joint3）
   速度峰值 123.48 °/s（请求 8 °/s）   加速度峰值 7862.8 °/s²

③ 跟踪误差 |q − ref|：中位 1.431°，最大 1.978°
   二阶差分(std)：参考 32.29 mdeg，实测 13.90 mdeg（实测 = 0.4 × 参考）

④ 频谱主峰 0.05 / 0.07 / 0.08 / 0.10 / 0.13 Hz

⑤ CAN：41 次采样，packets 1285802 → 1429639，errors 增量 0，dropped 增量 0
```

**参考轨迹单步跳变 >0.3°：3 次，全在运动起点**

| 时刻 | Δref3 |
|---|---|
| 29.60 s | +1.98° |
| 41.87 s | −0.69° |
| 54.89 s | −0.92° |

## 2.3 稳态误差（同一次采集，7318 个静止样本平均）

| 轴 | e=ref−q [deg] | τ [N·m] | g_URDF | ff | τ−ff | (τ−ff)/e |
|---|---|---|---|---|---|---|
| joint1 | +0.463 | 0.306 | −0.000 | −0.055 | +0.361 | 44.7 |
| joint2 | −0.620 | 1.506 | 2.081 | 2.384 | −0.879 | 81.2 |
| joint3 | −1.058 | 3.912 | 3.970 | 5.197 | −1.285 | 69.6 |
| joint4 | +0.078 | 0.131 | 0.082 | 0.099 | +0.032 | 23.8 |
| joint5 | −0.008 | −0.131 | 0.003 | −0.121 | −0.011 | 76.1 |
| joint6 | +0.263 | 0.034 | 0.025 | −0.079 | +0.113 | 24.6 |

当时代码里的配置 kp = 70 / 70 / 70 / 60 / 30 / 30。

## 2.4 监听数据：第 6 轮（两点轨迹之后）

文件：`/tmp/arm_monitor_20261214_005306.csv`

```
① /joint_states 8320 样本，中位 7.99 ms，最大间隔 333.65 ms（出现在 t=0.37 s）
② 参考速度峰值 113.36 °/s
③ 跟踪误差中位 1.759°，最大 2.845°
   二阶差分(std)：参考 26.31 mdeg，实测 7.06 mdeg（实测 = 0.3 × 参考）
④ 频谱主峰 0.09 / 0.12 / 0.15 / 0.18 / 0.21 Hz
⑤ CAN：76 次采样，packets 1285802 → 1596571，errors 增量 0，dropped 增量 0
```

**参考轨迹单步跳变 >0.3°：1 次**（`t=9.77s`，ref3 由 0.000 → +1.759°）

## 2.5 CAN 帧时间分布（`candump -ta`，15 秒）

```
帧数 22496   总时长 15.00 s          平均 1500 帧/s
间隔：中位 0.101 ms   p1/p99 0.001 / 6.648 ms   max 6.771 ms   std 1.802 ms

    0.00 ~  0.34 ms : 18745   (83.3%)
    0.34 ~  0.68 ms :  1329   ( 5.9%)
    0.68 ~  1.02 ms :   546   ( 2.4%)
    1.02 ~  6.09 ms :     0
    6.43 ~  6.77 ms :  1873   ( 8.3%)
```

## 2.6 速度对比实验（第 8 轮）

**用户观察：speed-30 的顿明显小于 speed-3。**

三份日志里 joint3 的实际运动：

| 日志 | 样本 | 最长运动 | joint3 走的角 | 平均速度 | 峰值速度 | 增量=0 的样本占比 |
|---|---|---|---|---|---|---|
| `arm_pose_log_20261214_010404.csv` | 5832 | 4.37 s | 9.3° | 2.1 °/s | 10.9 °/s | 54.0% |
| `arm_pose_log_20261214_010821.csv` | 3044 | 2.70 s | 9.4° | 3.5 °/s | 13.7 °/s | 35.2% |
| `arm_pose_log_20261214_010905.csv` | 8908 | 8.01 s | 13.6° | 1.7 °/s | 10.9 °/s | 60.4% |

位置读数的台阶实测为 **0.0218°**（所有关节一致）。
**⚠️ 更正：这不是编码器分辨率，而是 MIT 协议 16-bit 位置字段的量程台阶 ——
25 rad ÷ 65536 = 0.02186°，和实测完全吻合。命令下发时同样按这个格子取整。**
它的力矩影响约 kp × 一个台阶 = 70 × 3.8e-4 ≈ **0.027 N·m**，不足以引起"顿"。
3 °/s 时每个 8 ms 样本只走 0.024° ≈ 1.1 个量子；30 °/s 时应走 0.240° ≈ 11 个量子。

## 2.7 静摩擦的定量测量（成对双向逼近，2026-12-13/14）

| 轴 | 静摩擦半幅 f = Δτ/2 | 测量方法 |
|---|---|---|
| joint1 | 0.17 N·m | 同一目标从两侧逼近，两次 τ 之差除以 2 |
| joint2 | 0.24 N·m | 同上 |
| **joint3** | **1.37 N·m** | 同上 |
| joint4 | 0.04 N·m | 同上 |
| joint5 | 0.11 N·m | 同上 |
| joint6 | 0.01 N·m | 同上 |

同次测量中 `Δτ/Δq` 分别为 67.3 / 64.6 / 70.9 / 64.0 / 29.9 / 24.9，
与配置 kp（70/70/70/60/30/30）一致。

## 2.8 运动学精度（成对双向逼近，2026-12-14）

目标 `(100, 80, 300) mm / RPY (100, 20, 150)°`：

```
从下方逼近   位置误差 +5.819 mm
从上方逼近   位置误差 +6.863 mm
────────────────────────────
两次平均     位置误差  1.008 mm     ← 摩擦抵消后的估计
两次之差                 12.564 mm  ← 静摩擦滞后
```

---

# 第三部分　参考意见（**仅为参考，不是事实**）

> ⚠️ **以下全部是推断，没有一条被直接观测证实。请当作排查假设，不要当作结论。**

## 3.1 我认为已可排除的（有数据支撑，但仍属推断）

| 怀疑对象 | 依据 | 我的判断 |
|---|---|---|
| 命令生成频率/定时 | 三种方式（100 Hz 流式、250 Hz 流式、JTC 样条）都顿 | 排除 |
| 控制环定时 | `/joint_states` 与 `controller_state` 均 8.00 ms，std ≤ 0.22 ms | 排除 |
| CAN 丢帧/错误 | 两轮共 117 次采样，errors 与 dropped 增量均为 0 | 排除 |
| CAN 总线饱和 | 1500 fps × ~120 bit ≈ 180 kbit/s，对 1 Mbit/s 仅 18% | 排除 |
| 参考轨迹不平滑 | 第 6 轮运动段内已无台阶（仅启动 1 次） | 基本排除 |

## 3.2 我认为最可能的：joint3 静摩擦造成的粘滑

**支持的理由：**
- 2.7 节：joint3 静摩擦 1.37 N·m，是其它轴（0.04~0.24）的 6~30 倍；
- 2.6 节：**低速（3 °/s）明显比高速（30 °/s）更顿** —— 符合粘滑"低速更严重"的判据；
- 2.3 节：稳态误差 1.0~1.8°，粘着时误差在积累，滑脱时一次性释放。

**⚠️ 不确定的地方（必须读）：**
1. **没有任何直接观测到粘滑。** 没有末端加速度计、没有高速相机，
   只有"手感"和"速度对比"两个间接证据。
2. **2.6 节的日志其实不能证明速度差有 10 倍。**
   三份日志里 joint3 都只跑到 1.7~3.5 °/s（峰值 10.9~13.7）。
   原因是轨迹时长按**所有关节里最大的 Δq** 算，joint2/joint1 走得更多，
   把 joint3 拖慢了；`--max-speed` 是"所有关节的峰值上限"。
   **所以"30 vs 3"实际上更接近"13.7 vs 10.9"，差距远没有 10 倍。**
3. **"零增量占比 54%/35%/60%" 不能当粘滑证据。**
   编码器量子 0.0218°，3 °/s 时每样本只走 1.1 个量子，
   读数天然就是"走一下停一下"，量化的贡献和粘滑的贡献分不开。

## 3.3 我提出过、但被数据否定的假设

**`refresh_per_cycle` 造成 CAN 发送时序抖动。**

2.5 节的数据否定了它：帧确实"成簇"（83% 落在 0.34 ms 内），
但这是**设计使然**（每个控制周期把 12 帧一次发完），不是异常；
总线利用率只有 18%；簇内 12 帧的先后错开 <0.34 ms，相对 8 ms 周期可忽略。

## 3.4 我无法判断、也无法从 ROS 侧测量的

- **DM 电机内部的控制环行为**（MIT 模式下电机自己跑一个高速环，
  它如何响应不规则的命令更新，无法从 ROS 侧观测）。
- **USB-CAN 适配器的固件行为**（是否有内部批量提交/重传）。
- **机械层面的具体原因**（减速器磨合、线束拖拽、密封圈阻力）。

## 3.5 如果按我的判断做，建议的顺序（仅供参考）

| # | 做什么 | 代价 | 能确认什么 |
|---|---|---|---|
| 1 | 断电后用手转 joint3，和其它轴比阻力 | 1 分钟 | 摩擦是否真的异常大 |
| 2 | 给 `tau_ff` 加 Coulomb 摩擦前馈 `f·tanh(dq/ε)` | 改 C++ 约 1 小时 | 能否改善运动中的粘滑 |
| 3 | 末端贴加速度计或手机录慢动作 | 要硬件 | 直接看到粘滑波形 |
| 4 | 先放一放，直接做手眼标定 | 0 | 摩擦不影响标定（记录实测位姿）；抓取有视觉闭环 |

**我个人倾向先做 1（零成本），但 4 也完全合理** —— 2.8 节已确认运动学精度 1.008 mm，
摩擦只影响开环绝对定位。

---

# 附录　本轮排查中修掉的真实 bug（有代码可查）

| # | 问题 | 证据 | 状态 |
|---|---|---|---|
| 1 | `update_rate` 的 launch 参数无效（参数文件优先），导致 controller 250 / manager 125 打架 | 启动告警 + 日志 `update rate is 125 Hz` | 已统一为 125 |
| 2 | `refresh_per_cycle` 根本没接进 launch，传了也不生效 | 用户日志里始终是 `refresh_per_cycle=2` | 已补读取/传参/声明，验证渲染 0 与 2 |
| 3 | `gravity_theta.yaml` 是旧零位下辨识的，θ 质量向量物理上不可能（link1/link2 质量=0，合计 0.90 kg vs 实测 3.06 kg） | 与称重值逐项对比 | 已归档，改为 URDF 标称 + scale/trim |
| 4 | 流式路径每次运动起点有 0.9~2° 的命令台阶 | 日志里 `qc3: 20.000 → 19.114` | 已改为从 `self.cmd` 起算 |
| 5 | JTC 路径同样有起点台阶 | 参考轨迹单步 1.98/0.69/0.92° | 已改为两点轨迹，台阶 3→1 |
| 6 | `spin_until_future_complete` 与后台 spinner 冲突 | 报 `Executor is already spinning` | 改为轮询 future |


---

# 附录 D　2026-12-14 外部审阅后的更正与新增修复

> 外部审阅（另一 agent）通读了 `cartesian_pose_tool.py → JTC → HwArmHW::write() → MIT 帧 → 电机`
> 整条链，指出两处问题。以下三条我都**逐条核实过**，确认属实。

## D.1 更正：0.0218° 是 MIT 协议的量程台阶，不是编码器分辨率

`25 rad / 65536 = 0.02186°`，和实测的 0.0218° **完全吻合**。
它是 MIT 协议 16-bit 位置字段的量化，**命令下发时也按这个格子取整**。
力矩影响约 `kp × 一个台阶 = 70 × 3.8e-4 ≈ 0.027 N·m`，不足以引起"顿"。
（原文 §2.6 写成"编码器位置量子"，是错的。）

## D.2 确认：JTC 从实测位置开始插值新轨迹 —— 已修复

核实 `/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller_parameters.hpp`
第 79/80 行，确实同时存在 `open_loop_control` 与 `interpolate_from_desired_state`
两个 bool 参数，后者默认 false。

**已改**（`hw_arm_controllers.yaml` 的 `hw_arm_controller`）：

```yaml
interpolate_from_desired_state: true
```

precondition 已满足：`on_activate` 时 `pos_commands_` 已初始化为实测位置。

**这也解释了**：为什么 `cartesian_pose_tool.py` 里"把第一个路点设成上一条命令"
的绕法**不能完全消除台阶** —— JTC 仍然会从实测状态一步走到第一个路点。
设了 `interpolate_from_desired_state: true` 之后，那个绕法变成多余的（但无害）。

## D.3 确认：现有的摩擦补偿代码**从来没生效过**，而且用错了速度源

`hw_arm_hardware.cpp:1344`（核实过原文）：

```cpp
// ── 平滑的库仑摩擦补偿：f_c · tanh(dq/eps)，eps = 0.05 rad/s
if (gparams_.valid && gparams_.friction.size() == model_->nv()) {
    const double dq = vel_states_[i];          // ← 实测速度
    g[i] += gparams_.friction[i] * std::tanh(dq / 0.05);
}
```

两个问题：
1. **`gparams_.valid` 现在恒为 false**（因为已不再传 `gravity_params_path`），
   所以这段代码**从来不执行**；
2. 即使执行，它用的是 `vel_states_`（实测速度）—— **粘住时实测速度是 0，
   `tanh(0)=0`，恰好在最需要补偿的时刻补 0 N·m**。

## D.4 新增：摩擦前馈（用**命令速度**，默认关闭）

**已在 `write()` 里加：**

```cpp
const double fr = tau_scale * friction_ff_[i] *
                  std::tanh(vel_commands_[i] / friction_eps_);
const double ff = gscale * g[i] + tau_scale * gravity_trim_[i] + fr;
```

**参数（launch 可传，默认关闭）：**

| 参数 | 默认 | 含义 |
|---|---|---|
| `friction_ff` | `0 0 0 0 0 0` | 6 个或 1 个，库仑摩擦前馈 N·m。全 0 = 关闭 |
| `friction_eps` | `0.02` | tanh 斜率 rad/s |

**特性：**
- 用 `vel_commands_`（JTC 已经通过 `command_interfaces: velocity` 送过来），
  所以**运动中**有补偿、**静止时**（命令速度=0）输出 0 →
  **不影响静止精度，也不影响已经标定好的重力参数**。
- 随 `tau_scale` 一起斜坡，不会在使能瞬间跳变。

**试用建议（谨慎）：**

```bash
$HW_ARM_SCRIPTS/arm_up.sh        # 或手工 launch，加：
#   friction_ff:="0 0 0.9 0 0 0"     ← 实测 joint3 静摩擦 1.37，先给 60~80%
#   friction_eps:=0.02
```

- **先只给 joint3**，取 1.37 的 60~80%（约 0.8~1.1 N·m）；
- **不要一次给到 100%** —— 摩擦是符号函数，过补偿会让关节在目标附近来回摆动；
- 从 **0.9** 起，看有没有改善、有没有振；再微调。

## D.5 外部审阅建议的更干净的粘滑判别实验

报告 §3.2/附录 C 的"30 vs 3 °/s"其实没有形成 10 倍速度差。
更干净的做法：**只动 joint3**。

```bash
# 同一段 joint3 行程，用 --move-time 直接给时长，别用 --max-speed
# （--max-speed 是按所有关节里最大的 Δq 算时长，joint2/1 会把 joint3 拖慢）
```

**判据：**
- **真粘滑**：位置长时间不变（**几十个样本**）后突然跳一段；
- **纯量化取整**：只有 **1~2 个样本**的零增量游程。

这个判据能把"量化"和"粘滑"分开 —— 建议下次按这个跑。
