# hw_arm_vision

hw_arm 的**视觉接入层**：D435 启动、相机安装 xacro、手眼标定（eye-in-hand）、点云验证。

> ⚠️ **本包不含 RealSense 驱动本体。** 驱动用 apt 的官方包，版本与本机
> `/home/linux/D435` 下的源码完全一致，所以**不需要从源码编译**：
>
> | 包 | 版本 | 状态 |
> |---|---|---|
> | `ros-jazzy-librealsense2` | 2.59.1 | 已装 |
> | `ros-jazzy-realsense2-camera` | 4.59.1 | 已装 |
> | `ros-jazzy-realsense2-camera-msgs` | 4.59.1 | 已装 |
> | `ros-jazzy-realsense2-description` | 4.59.1 | 已装 |
>
> `/home/linux/D435` 里的 `librealsense-2.59.1` / `realsense-ros-4.59.1`
> **是同样的版本**，留作参考即可，不要重复编译（会覆盖 apt 装的库）。

---

## 1. 这个包里有什么

```
hw_arm_vision/
├── config/
│   ├── camera.yaml         D435 参数（分辨率、对齐、滤波、publish_tf=false）
│   └── hand_eye.yaml       标定板定义 + 标定结果（默认 valid:false 占位）
├── launch/
│   └── camera.launch.py    启动 D435（包装官方 rs_launch.py）
├── urdf/
│   └── d435_mount.xacro    相机安装宏：tool0/gr_baselink -> d435_link -> 光学系
├── scripts/
│   ├── hand_eye_calibrate.py  eye-in-hand 标定（不控制机械臂）
│   └── hand_eye_solver.py     手眼标定求解
└── test/
    └── test_vision_package.py  静态检查（YAML/xacro/脚本），不需要硬件
```

---

相机自检、画面测试和点云探针的源文件在仓库顶层 `tools/diagnostics/vision/`，可通过下文的 `ros2 run` 命令运行。

## 2. 相机怎么接

**D435 必须接 USB 3.x。** 实测两种接法差异巨大：

| 接法 | 协商速度 | 结果 |
|---|---|---|
| USB 3.1 Hub（`2-1.x`） | 5000 Mbps | ✅ 640x480x30 的 depth + color + 点云 全通 |
| USB 2.1 Hub（`1-3.x`） | 480 Mbps | ❌ 只有 depth 出数据，**color 和点云全空** |

确认方法：

```bash
lsusb -d 8086:
# Bus 002 ...   <- Bus 002 是 USB3 总线，正确
# Bus 001 ...   <- Bus 001 是 USB2 总线，带宽不够

ros2 run hw_arm_vision check_camera.py
```

驱动起来时日志里也有直接证据：

```
[realsense2_camera_node]: Device USB type: 3.2   <- 正常
[realsense2_camera_node]: Device USB type: 2.1   <- 带宽不足
```

---

## 3. 快速开始

### ① 只起相机

```bash
source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
ros2 launch hw_arm_vision camera.launch.py
```

话题（`camera_namespace` 默认空，所以是 `/d435/...`）：

```
/d435/color/image_raw
/d435/color/camera_info
/d435/depth/image_rect_raw
/d435/aligned_depth_to_color/image_raw
/d435/depth/color/points          ← 抓取算法的输入
```

自检：

```bash
ros2 run hw_arm_vision check_camera.py --namespace /d435
```

**USB 只有 2.x 时先降级跑通链路：**

```bash
# ⚠️ 参数名沿用官方那套（自定义名会触发 rs_launch 的 not-supported 警告）
ros2 launch hw_arm_vision camera.launch.py \
    depth_module.depth_profile:=480x270x15 \
    rgb_camera.color_profile:=480x270x15
```

### ② 把相机加进 URDF

**这一步不做，点云就无法转到 `base_link`**（`d435_link` 这些 frame 根本不存在）。

在 `hw_arm_description/urdf/hw_arm.urdf.xacro` 里加：

```xml
<xacro:arg name="with_camera" default="true" />
<xacro:arg name="camera_xyz" default="0 0 0.03" />
<xacro:arg name="camera_rpy" default="0 -1.5708 0" />

<xacro:include filename="$(find hw_arm_vision)/urdf/d435_mount.xacro" />

<xacro:if value="$(arg with_camera)">
  <xacro:d435_mount
      parent_link="gr_baselink"
      xyz="$(arg camera_xyz)"
      rpy="$(arg camera_rpy)" />
</xacro:if>
```

⚠️ `camera_xyz` / `camera_rpy` 必须**实测**，不要猜。量法：

- `xyz`：相机光心相对 `gr_baselink` 原点的偏移（毫米级即可）
- `rpy`：镜头朝向。`rpy="0 -1.5708 0"` 表示镜头朝 +z（顺着夹爪指向）

### ③ 验证点云

```bash
# 机器人 + 相机都起来
ros2 run hw_arm_vision pointcloud_probe.py --topic /d435/depth/color/points
```

输出会告诉你点云在 `base_link` 下的包围盒、质心、z 中位数。

**判据：** 若桌面就是 `base_link` 的 xy 平面，z 中位数应接近 0。
偏了几厘米 ⇒ 相机安装 `xyz` 或手眼标定不对。

---

## 4. 手眼标定

### 准备

1. 打印 ChArUco 板（`config/hand_eye.yaml` 里默认 5×7、方格 30 mm、标记 22 mm）
2. **用卡尺实测**方格边长和标记边长，改 yaml —— 打印机缩放会让结果系统性偏大
3. 把板固定在桌上，板面朝向机械臂工作空间

### 采集

```bash
# 终端 1：相机
ros2 launch hw_arm_vision camera.launch.py

# 终端 2：机器人（要发 TF）
ros2 launch hw_arm_bringup hw_arm.launch.py use_fake_hardware:=false \
    can_interface:=can0 rviz:=false \
    controllers:=joint_state_broadcaster,hw_arm_controller \
    gravity_compensation:=true return_to_zero:=false

# 终端 3：标定
ros2 run hw_arm_vision hand_eye_calibrate.py \
    --output ~/hw_arm/hw_arm_ws/src/hw_arm_vision/config/hand_eye.yaml
```

**⚠️ 标定脚本不控制机械臂。** 你用 `goto_pose.py` 把臂摆到不同位姿，
每摆好一个回车采样。这样最安全。

### 采集要求

| 项 | 要求 | 原因 |
|---|---|---|
| 位姿数 | **≥ 12**，建议 15~20 | 少于 12 时 `calibrateHandEye` 病态 |
| 姿态多样性 | 位姿间最大夹角 **≥ 30°** | 只绕一个轴转会退化 |
| 单次重投影 | **< 2 px** | 超过说明板没检测准 |
| 板在画面中 | 完整可见、不要贴边 | 角点不足会失败 |

### 结果判读

```
AX=XB 残差 RMS = 2.3 mm   （< 5 mm 算好）
位姿数 = 16，最大夹角 = 47.1°
```

残差偏大时依次检查：标定板尺寸量错 → 位姿太少 → 旋转太单一 → 相机内参不对。

---

## 5. 相机 TF 的归属（重要设计决定）

```
tool0  ──(URDF 固定关节)──>  d435_link  ──(URDF 固定关节)──>  d435_*_optical_frame
        ↑
   robot_state_publisher 发布，跟随机械臂实时更新
```

所以 `config/camera.yaml` 里 **`publish_tf: false`** —— 让 realsense 自己发 TF
会和 URDF 打架，表现为点云在 RViz 里"抖动"或"飞到别处"。

代价：**必须**在 URDF 里 include `d435_mount.xacro`，否则 `d435_link` 不存在。

---

## 6. 还没做的事（诚实清单）

| 项 | 状态 |
|---|---|
| D435 驱动 | ✅ apt 已装 2.59.1 / 4.59.1 |
| 相机 launch + 参数 | ✅ 本包 |
| 相机 URDF 宏 | ✅ 本包（**安装位姿需要你实测**） |
| 手眼标定脚本 | ✅ 本包（**尚未实际标定过**） |
| 点云转 base_link 验证 | ✅ 本包 |
| **相机加进主 URDF** | ❌ 待做（需要实测安装位姿） |
| **实际手眼标定** | ❌ 待做（需要标定板） |
| **点云分割 / 物体提取** | ❌ 未做 |
| **抓取检测（GraspNet 等）** | ❌ 未做 |
| **夹爪驱动** | ❌ 夹爪关节在 URDF 里是 `fixed`，没有电机 |

---

## 7. 测试

```bash
colcon test --packages-select hw_arm_vision
colcon test-result --verbose
```

只做静态检查（YAML 能解析、xacro 能展开、脚本能编译、没有写死的家目录），
**不需要相机和机器人**。
