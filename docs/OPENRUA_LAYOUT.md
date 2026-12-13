# OpenRUA 在 hw_arm 里的目录划分

> **一句话：`openRUA/` 是上游纯净源码（不入库），`openrua_hw_arm/` 是我们对它的适配（入库）。
> 两者平级、互不侵入。**

---

## 1. 为什么这么分

我们既要**用** OpenRUA，又要**改**它 —— 具体是"填它的机器人 profile"。

如果直接把我们的配置塞进 `openRUA/` 里，会有两个后果：

```
① `cd openRUA && git status` 永远有未提交文件
   -> 出问题时**分不清是我们的改动还是上游的**
   -> 上游升级时 git 会冲突

② 上游升级（v0.33.3 -> 以后）时，我们的改动会被冲掉
```

所以要分开：

```
变化的东西（我们的）  和  不变的东西（上游的）  物理隔离
```

---

## 2. 目录结构

```
hw_arm/
├── openRUA/                    ← 上游 clone，**不入库**（.gitignore）
│   ├── .git/                   ← 上游完整的 git 历史
│   ├── openrua/                ← pip 包源码
│   │   ├── configs/connect/robot.yaml        ← ★ profile 模板（TODO 骨架）
│   │   ├── sandbox/workspace/tools/perception/
│   │   │   ├── cam_snap.py     ← ★ 上游给的"拍照"工具
│   │   │   └── px2world.py     ← ★ 上游给的"像素→3D"工具
│   │   └── ...
│   ├── docs/connect.md         ← ★ 怎么接一台新机器人（官方说明）
│   └── ...
│
├── openrua_hw_arm/             ← **我们的适配，入库**
│   ├── robot.yaml              ← 填好的 profile（robot.yaml 模板的填写版）
│   ├── robot.mock.yaml         ← mock 后端版本（不用真机也能跑）
│   ├── cameras/
│   │   ├── d435.yaml           ← 全局深度相机描述
│   │   └── usb720.yaml         ← 腕部 2D 相机描述
│   ├── driver/mock.launch.py   ← mock 驱动
│   └── README.md               ← 适配评估 + 和上游的对应关系
│
├── OPENRUA_COMMIT              ← 入库：钉住上游 tag/commit，方便复现
└── hw_arm_ws/                  ← ROS 2 工作区（机械臂本体）
```

**⭐ 关键点：`openrua_hw_arm/robot.yaml` 不是"另一个配置文件"，
它是 `openRUA/openrua/configs/connect/robot.yaml` 那个 **TODO 模板的填写版**。**

**上游模板（17 行，全是 TODO）：**
```yaml
machine:
  backend:
    kind: real
    ros_distro: TODO    # the drivers' ROS 2 distro: humble or jazzy
    launch: TODO        # one command starting every driver
  robot:
    model: TODO
  cameras:
    list: []            # {name, type: cameras/<model>.yaml, mount: wrist | fixed}
```

**我们的（8 KB，全部填好）：**
```yaml
machine:
  backend:
    kind: real
    ros_distro: jazzy
    launch: "source .../setup.bash && ros2 launch hw_arm_bringup hw_arm.launch.py ..."
  robot:
    model: hw_arm (6-DOF DM 电机 + 平行夹爪)
  cameras:
    list:
      - {name: global, type: cameras/d435.yaml,   mount: fixed}
      - {name: wrist,  type: cameras/usb720.yaml, mount: wrist}
```

---

## 3. ⚠️ 铁律

| 规则 | 为什么 |
|---|---|
| **`openRUA/` 里一个字都不许改** | `git status` 必须永远干净，否则分不清谁的锅 |
| **要改行为，改 `openrua_hw_arm/`** | 那是我们的地盘 |
| **要改 OpenRUA 的**代码**，先开 issue 或 fork** | 否则升级必冲突 |
| **升级上游只改 `OPENRUA_COMMIT`** | 版本钉定唯一入口 |

**检查上游是否被污染：**

```bash
$HW_ARM_SCRIPTS/setup_openrua.sh --check
```

**期望输出：**
```
  当前：v0.33.3  f120818ac0...
  纯净：✅ git status 干净
  和钉定的 commit 一致 ✅
```

**如果报 "有 N 个未提交改动 —— 上游源码不纯净了"，说明有人（可能是我）改到了不该改的地方，要挪回 `openrua_hw_arm/`。**

---

## 4. 重建 / 升级

### 重建（比如换机器、或删了）

```bash
source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
$HW_ARM_SCRIPTS/setup_openrua.sh
```

### 升级到新版本

```bash
# ① 改 OPENRUA_COMMIT 里的 tag/commit
# ② 重建
$HW_ARM_SCRIPTS/setup_openrua.sh --force
# ③ ⚠️ 必做：对比 profile 模板有没有字段变化
diff openRUA/openrua/configs/connect/robot.yaml openrua_hw_arm/robot.yaml | head -40
# ④ 确认我们的 robot.yaml 还能加载
openrua doctor ./openrua_hw_arm/robot.yaml
```

**⚠️ 第 ③ 步最容易漏 —— 上游加/改了字段，我们的 `robot.yaml` 可能就不合法了。**

---

## 5. 上游文档的入口（读这些就够）

| 想搞清楚 | 读 |
|---|---|
| **怎么接一台新机器人** | `openRUA/docs/connect.md` |
| **profile 有哪些字段** | `openRUA/openrua/configs/connect/robot.yaml`（模板本身就是说明） |
| **相机怎么描述** | `openRUA/openrua/configs/connect/` 下其它机器人的例子 |
| **架构总览** | `openRUA/docs/architecture.md` |
| **CLI 命令** | `openRUA/docs/cli.md` |
| **沙箱里有什么工具** | `openRUA/openrua/sandbox/workspace/tools/` |

**⭐ 其中 `cam_snap.py` 和 `px2world.py` 是我们要重点关注的两个 —— 它们是
"agent 怎么看世界"的唯一入口，我们的相机适配最终要落到这两个脚本能用的形式上。**

---

## 6. 我们的适配目前做到哪一步

**详见 `openrua_hw_arm/README.md`。要点：**

| 项 | 状态 |
|---|---|
| `robot.yaml` 骨架 | ✅ 已填 |
| `robot.mock.yaml`（假驱动） | ✅ 有 |
| 相机描述 `d435.yaml` / `usb720.yaml` | ⚠️ 有草稿，等标定后填内参/外参 |
| `cam_snap` 能用我们的话题 | ❌ 未验证 |
| `px2world` 能用我们的外参 | ❌ 未验证 |
| 急停 / 人工确认闸 | ⚠️ 规则写了，未实现 |

---

## 7. 一个容易搞混的点

```
openRUA      <- 大写 RUA，上游项目名，目录名和 pip 包名一致
openrua      <- 小写，pip 包内部的 Python 包目录名（在 openRUA/openrua/）
openrua_hw_arm  <- 我们的适配目录（下划线分隔）
```

**在 Linux 上 `openRUA` 和 `openrua` 可以共存，但**非常容易打错**。
所以我们的适配目录叫 `openrua_hw_arm`，明确不是 OpenRUA 的一部分。**
