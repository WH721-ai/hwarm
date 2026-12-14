#!/usr/bin/env python3
"""末端位姿控制 + 后台数据记录 —— 用于验证运动学精度与控制实时性

════════════════════════════════════════════════════════════════════════════
用途
════════════════════════════════════════════════════════════════════════════
你在终端里敲一个**末端位姿**，机械臂解 IK 走过去；
后台全程记 /joint_states，退出时给出：

    · 采样间隔的**抖动**（控制/通信实时性）
    · 运动过程中的**跟随误差**（q_actual − q_cmd）
    · 到位后的**末端精度**（FK(实测 q) 与目标的差，位置 mm / 姿态 deg）

════════════════════════════════════════════════════════════════════════════
终端命令
════════════════════════════════════════════════════════════════════════════
    x y z r p y        目标位姿：位置 mm，姿态 RPY 度
    x y z qx qy qz qw  目标位姿：位置 mm，姿态四元数（7 个数自动识别）
    fk                 打印当前末端位姿（基座系）
    q                  打印当前关节角
    home               回零位
    speed N            改速度上限（°/s）
    mark 名字          在日志里插一个标记（方便事后对齐）
    help / quit

    ⚠️ 只接受**基座系**的绝对位姿。想"往右挪 20 mm"就自己加。

════════════════════════════════════════════════════════════════════════════
日志
════════════════════════════════════════════════════════════════════════════
默认一直记，文件 /tmp/arm_pose_log_<时间>.csv，列：

    t_recv       收到消息的墙钟时间（monotonic，秒）
    t_stamp      消息头里的时间戳（秒，ros 时钟）
    q1..q6       实测关节角（rad）
    dq1..dq6     实测关节速度
    tau1..tau6   实测关节力矩
    qc1..qc6     当时**正在下发**的命令（rad）
    tag          标记（空 = 普通样本）

⚠️ 记录在回调里只做 append（deque），落盘在独立线程 —— 不阻塞 250 Hz 的
   /joint_states 回调，否则测出来的"实时性"是被自己污染过的。

════════════════════════════════════════════════════════════════════════════
用法
════════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # ① 机械臂已经用 hw_arm.launch.py 起好、已使能、重力补偿已开
    # ② 进交互
    python3 $HW_ARM_SCRIPTS/cartesian_pose_tool.py

    # 单发一条（执行完就退出）
    python3 $HW_ARM_SCRIPTS/cartesian_pose_tool.py --pose "150 0 300 180 0 0"

    # 只分析已有日志
    python3 $HW_ARM_SCRIPTS/cartesian_pose_tool.py --analyze /tmp/xxx.csv

⚠️ 前提：follow_joint_trajectory 不用，本工具发的是
   /hw_arm_forward_position_controller/commands（和 gravity_tune.py 一样）。
   所以 launch 里必须启动 hw_arm_forward_position_controller。
"""

from __future__ import annotations

import argparse
import collections
import csv
import math
import os
import sys
import threading
import time

import numpy as np

try:
    import pinocchio as pin
except ImportError:
    print("❌ 找不到 pinocchio")
    sys.exit(2)

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from rclpy.action import ActionClient
except ImportError:
    print("❌ 找不到 rclpy —— 先 source env.sh")
    sys.exit(2)

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
CMD_TOPIC = "/hw_arm_forward_position_controller/commands"   # 旧路径，仅 --legacy 用
JTC_ACTION = "/hw_arm_controller/follow_joint_trajectory"    # ⭐ 正常走这个
EE_FRAME = "tool0"

# ⭐ 安全起始位形（不是 URDF 零位！）
#   零位贴着机械限位（joint2 距下限 0.41°、joint3 距 1.71°），在那儿：
#     · 结构在分担负载，重力模型最不准
#     · 往负方向一步都走不了
#     · 重力标定的采样点本来也避开了零位区
#   所以日常测试从这儿出发：joint2/joint3 各距下限 40° 以上，四个方向都有余量。
HOME_Q_DEG = [0.0, 20.0, 20.0, 0.0, 0.0, 0.0]

# 是否退回旧的"流式发 position 命令"路径（默认关闭，正常走 JTC）
LEGACY_STREAM = {"on": False}

# 五次多项式 s(a)=10a³−15a⁴+6a⁵ 的峰值斜率
PEAK_SLOPE = 1.875


# ═════════════════════════════════════════════════════════════════════════════
# 运动学
# ═════════════════════════════════════════════════════════════════════════════
class Kin:
    def __init__(self, urdf, limits_yaml):
        self.m = pin.buildModelFromUrdf(urdf)
        self.d = self.m.createData()
        self.fid = self.m.getFrameId(EE_FRAME)
        if self.fid >= self.m.nframes:
            raise RuntimeError(f"URDF 里没有 frame {EE_FRAME}")
        import yaml
        lim = yaml.safe_load(open(limits_yaml, encoding="utf-8"))
        self.LO = np.array([lim[f"joint{j}"]["limit"]["lower"] for j in range(1, 7)])
        self.HI = np.array([lim[f"joint{j}"]["limit"]["upper"] for j in range(1, 7)])
        self.VEL = np.array([lim[f"joint{j}"]["limit"]["velocity"] for j in range(1, 7)])

    def fk(self, q):
        pin.forwardKinematics(self.m, self.d, q)
        pin.updateFramePlacement(self.m, self.d, self.fid)
        T = self.d.oMf[self.fid]
        return T.translation.copy(), pin.Quaternion(T.rotation).coeffs()

    def _ik_once(self, tp, tq, q0, iters=400, tol=1e-7, margin=0.02):
        q = np.clip(np.array(q0, float), self.LO + margin, self.HI - margin)
        Tt = pin.SE3(pin.Quaternion(tq / np.linalg.norm(tq)).matrix(), tp)
        best = (1e9, q.copy())
        for it in range(iters):
            pin.forwardKinematics(self.m, self.d, q)
            pin.updateFramePlacement(self.m, self.d, self.fid)
            err = pin.log6(self.d.oMf[self.fid].inverse() * Tt).vector
            n = float(np.linalg.norm(err))
            if n < best[0]:
                best = (n, q.copy())
            if n < tol:
                return q, True, n, it
            J = pin.computeFrameJacobian(self.m, self.d, q, self.fid, pin.LOCAL)
            lam = 1e-4 + 1e-3 * n
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
            step = float(np.linalg.norm(dq))
            if step > 0.5:
                dq *= 0.5 / step
            q = np.clip(pin.integrate(self.m, q, dq), self.LO + margin, self.HI - margin)
        return best[1], False, best[0], iters

    def ik(self, tp, tq, q_seed, n_seeds=12):
        """从 q_seed 起解；失败则多种子重试。返回 (q, ok, 残差)"""
        q, ok, e, _ = self._ik_once(tp, tq, q_seed)
        if ok:
            return q, True, e
        rng = np.random.default_rng(1234)
        for _ in range(n_seeds):
            s = np.array([rng.uniform(self.LO[i] + 0.05, self.HI[i] - 0.05)
                          for i in range(6)])
            q2, ok2, e2, _ = self._ik_once(tp, tq, s)
            if ok2:
                return q2, True, e2
        return q, False, e


def rpy_to_quat(roll, pitch, yaw):
    """RPY（弧度）-> 四元数 xyzw，与 Pinocchio 的 R = Rz·Ry·Rx 一致"""
    return pin.Quaternion(pin.rpy.rpyToMatrix(roll, pitch, yaw)).coeffs()


def quat_to_rpy_deg(q):
    R = pin.Quaternion(q / np.linalg.norm(q)).matrix()
    return np.degrees(pin.rpy.matrixToRpy(R))


def pose_error(tp, tq, ap, aq):
    """返回 (位置误差 m, 姿态误差 rad)"""
    dp = float(np.linalg.norm(np.asarray(ap) - np.asarray(tp)))
    Rt = pin.Quaternion(np.asarray(tq) / np.linalg.norm(tq)).matrix()
    Ra = pin.Quaternion(np.asarray(aq) / np.linalg.norm(aq)).matrix()
    dR = Rt.T @ Ra
    ang = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1.0) / 2.0)))
    return dp, ang


# ═════════════════════════════════════════════════════════════════════════════
# 日志
# ═════════════════════════════════════════════════════════════════════════════
class Logger:
    """回调里只 append；落盘在独立线程。"""

    def __init__(self, path):
        self.path = path
        self.buf = collections.deque(maxlen=200000)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.n = 0
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def push(self, row):
        with self.lock:
            self.buf.append(row)
            self.n += 1

    def _run(self):
        new = not os.path.exists(self.path)
        with open(self.path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(
                    ["t_recv", "t_stamp"]
                    + [f"q{i}" for i in range(1, 7)]
                    + [f"dq{i}" for i in range(1, 7)]
                    + [f"tau{i}" for i in range(1, 7)]
                    + [f"qc{i}" for i in range(1, 7)]
                    + ["tag"])
            while not self.stop.is_set():
                time.sleep(0.5)
                with self.lock:
                    items = list(self.buf)
                    self.buf.clear()
                for r in items:
                    w.writerow(r)
                f.flush()

    def close(self):
        self.stop.set()
        self.t.join(timeout=3.0)
        with self.lock:
            items = list(self.buf)
            self.buf.clear()
        if items:
            with open(self.path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                for r in items:
                    w.writerow(r)
        return self.n


# ═════════════════════════════════════════════════════════════════════════════
# ROS 节点
# ═════════════════════════════════════════════════════════════════════════════
class Arm(Node):
    def __init__(self, logger):
        super().__init__("cartesian_pose_tool")
        # ⚠️ 2026-12-14：**后台 spin**。
        #    原来在 move() 的循环里调 spin_once，一旦回调处理慢了，
        #    整个发布循环就被拖慢 —— 命令台阶变得不均匀，表现出来就是"一顿一顿"。
        #    现在 spin 交给独立线程，主线程只按时间发命令，发布节奏不受回调影响。
        self._stop_spin = threading.Event()
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()
        self.q = None
        self.dq = None
        self.tau = None
        self.stamp = 0.0
        self.last = None
        self.cmd = np.zeros(6)          # 当前正在下发的命令（= 最后一次发布的）
        self.cmd_valid = False
        self.jtc_code = 0
        self.jtc_msg = ""
        self.logger = logger
        self.tag = ""
        self.create_subscription(JointState, "/joint_states", self._cb, 200)
        self.pub = self.create_publisher(Float64MultiArray, CMD_TOPIC, 10)
        self.jtc = ActionClient(self, FollowJointTrajectory, JTC_ACTION)

    def _spin_loop(self):
        while not self._stop_spin.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.002)
            except Exception:      # noqa: BLE001  (context 关闭时正常退出)
                return

    def stop_spin(self):
        self._stop_spin.set()
        self._spin_thread.join(timeout=1.0)

    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        self.q = np.array([msg.position[idx[j]] for j in JOINTS])
        self.dq = (np.array([msg.velocity[idx[j]] for j in JOINTS])
                   if len(msg.velocity) == len(msg.name) else np.zeros(6))
        self.tau = (np.array([msg.effort[idx[j]] for j in JOINTS])
                    if len(msg.effort) == len(msg.name) else np.zeros(6))
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.last = time.monotonic()
        if not self.cmd_valid:
            # 第一次收到状态：把"当前命令"对齐到实测位置，
            # 否则第一个 move() 会从 0 跳到目标，那一步就是个大台阶。
            self.cmd = self.q.copy()
            self.cmd_valid = True
        if self.logger is not None:
            self.logger.push(
                [f"{self.last:.6f}", f"{self.stamp:.6f}"]
                + [f"{v:.6f}" for v in self.q]
                + [f"{v:.6f}" for v in self.dq]
                + [f"{v:.6f}" for v in self.tau]
                + [f"{v:.6f}" for v in self.cmd]
                + [self.tag])

    def wait(self, timeout=15.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            time.sleep(0.02)      # spin 在后台线程里，这里只等状态
            if self.q is not None and (time.monotonic() - self.last) < 0.3:
                return True
        return False

    # ── 运动 ────────────────────────────────────────────────────────────────
    def move(self, goal, max_speed_deg, min_time=2.0, guard=0.35):
        """走到 goal 关节角。

        默认：算出时长后交给 **JTC** 内部插值（正规控制链）。
        --legacy：退回流式 position 命令（旧路径，绕开 JTC）。
        """

        time.sleep(0.02)          # spin 在后台线程
        # ⭐ 2026-12-14：**默认走 JTC**。算出时长后交给控制器内部插值，
        #    Python 只负责"发一条轨迹"，不再流式发命令。
        _p0 = (self.cmd if self.cmd_valid else self.q)
        dq_max0 = float(np.max(np.abs(np.asarray(goal, float) - _p0)))
        T0 = max(min_time, PEAK_SLOPE * dq_max0 / np.radians(max_speed_deg))
        if not LEGACY_STREAM.get("on", False):
            return self.move_jtc(goal, T0)
        # ↓↓↓ 以下只在 --legacy 时走（流式发 position 命令，旧路径）↓↓↓
        # ⚠️ 起点必须用**上一条命令**（self.cmd），不能用实测位置。
        #
        #    实测到的现象：每次 move() 开始时，命令都有一个台阶 ——
        #        qc3:  20.000 -> 20.000 -> 20.000 -> **19.114** -> 19.114 ...
        #        台阶 0.89~1.96°，出现在**每次运动的第一个样本**
        #    原因：机械臂到不了命令位（下沉了 1~2°），
        #          而新一段运动又从**实测位置**起算 -> 命令从"上个目标"跳回"实际位置"。
        #    这个台阶直接作用在 kp 上，就是"抖"的来源（0.9°×70 = 63 N·m 的冲击）。
        #
        #    从 self.cmd 起算，命令流就是连续的：上一条命令 = 上一段的目标，
        #    机械臂只是滞后一点，不会让设定值跳变。
        q0 = (self.cmd.copy() if self.cmd_valid else self.q.copy())
        dq_max = float(np.max(np.abs(goal - q0)))
        T = max(min_time, PEAK_SLOPE * dq_max / np.radians(max_speed_deg))
        # ⚠️ 2026-12-14：发布频率 100 Hz -> **250 Hz**。
        #    控制器是 125 Hz，原来只发 100 Hz：命令每 10 ms 更新一次，而控制每 8 ms
        #    采样一次，于是有的周期拿到新命令、有的拿到旧的 —— 速度一快一慢交替，
        #    人眼/手感就是"一顿一顿"。发到 250 Hz（2 倍于控制频率）后，
        #    每个控制周期都能拿到"新一点"的命令，台阶坡度均匀。
        rate = 250.0
        period = 1.0 / rate
        t0 = time.monotonic()
        k = 0
        while True:
            now = time.monotonic()
            a = min(1.0, (now - t0) / T)
            s = 10 * a ** 3 - 15 * a ** 4 + 6 * a ** 5
            cmd = q0 + (goal - q0) * s
            self.cmd = cmd
            m = Float64MultiArray()
            m.data = [float(x) for x in cmd]
            self.pub.publish(m)
            k += 1
            if a >= 1.0:
                break
            # 绝对时间基准，不累积漂移
            tn = t0 + k * period
            rem = tn - time.monotonic()
            if rem > 0:
                time.sleep(rem)
            if self.q is not None:
                dev = float(np.max(np.abs(self.q - cmd)))
                if dev > guard:
                    raise RuntimeError(
                        f"跟随误差 {np.degrees(dev):.1f}° 过大，中止（撞到东西？补偿不足？）")
        return T

    def move_jtc(self, goal, duration, wait=True):
        """走 **JTC**（FollowJointTrajectory）—— 这是正规控制链。

        ══ 为什么不能用"流式发 position 命令" ══
        forward_position_controller 是零阶保持：命令流由 Python 按时间发，
        Python 的定时抖动直接变成命令台阶，电机跟着台阶走 -> 一顿一顿。
        而且这条路**绕过了**我们设计的 ROS 实时控制层，跟 RK3588 上要跑的
        架构不一致。

        JTC 的做法：给**一串带时间的路点**，它在控制器内部按控制频率(125 Hz)
        自己插值。命令流与 Python 的定时完全解耦；再加 command_interfaces
        里的 velocity，dq_des 会喂给电机 MIT 帧，跟踪滞后也基本消失。

        单路点（终点 + 零速度）时 JTC 用五次样条插值 -> 天然是 S 曲线加减速。
        """
        if not self.jtc.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f"连不上 {JTC_ACTION} —— launch 里启动 hw_arm_controller 了吗？")
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)

        # ⭐⭐ 关键：**第一个路点 = 上一条命令**，不是"只给终点"。
        #
        # 为什么：JTC 收到新轨迹时，是用**当前实际状态**当起点的。
        # 而机械臂有稳态误差（实测 0.5~1.1°），所以
        #     跳变前的命令 = 旧目标 A
        #     实际所在     = A − 1°
        # JTC 从"实际"起步 -> 命令从 A **跳到** A−1°
        # -> kp×1° ≈ 1.2 N·m 的力矩冲击 -> 就是那一下"顿"。
        #
        # 把上一目标作为 t=0 的路点，命令流就**连续**了：
        #     命令从 A 出发（和电机当前收到的完全一致），
        #     再用 duration 平滑走到 B，顺便把 1° 的下垂补回来。
        p0 = JointTrajectoryPoint()
        p0.positions = [float(x) for x in (self.cmd if self.cmd_valid else self.q)]
        p0.velocities = [0.0] * 6
        p0.time_from_start.sec = 0
        p0.time_from_start.nanosec = 0

        p1 = JointTrajectoryPoint()
        p1.positions = [float(x) for x in goal]
        p1.velocities = [0.0] * 6
        p1.time_from_start.sec = int(duration)
        p1.time_from_start.nanosec = int((duration - int(duration)) * 1e9)

        traj.points = [p0, p1]
        g = FollowJointTrajectory.Goal()
        g.trajectory = traj
        fut = self.jtc.send_goal_async(g)
        # ⚠️ 不能用 rclpy.spin_until_future_complete —— 后台 spinner 已经占着
        #    executor，再 spin 会抛 "Executor is already spinning"。
        #    这里只**轮询 future**，由后台里那个 spin 线程推进它。
        t_send = time.monotonic()
        while not fut.done():
            time.sleep(0.005)
            if time.monotonic() - t_send > 5.0:
                raise RuntimeError(f"JTC 5 秒内没响应 goal —— {JTC_ACTION} 在吗？")
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("JTC 拒绝了这条轨迹")
        self.cmd = np.array(goal, dtype=float)
        if not wait:
            return duration
        rf = gh.get_result_async()
        t0 = time.monotonic()
        while not rf.done():
            time.sleep(0.01)
            if time.monotonic() - t0 > duration + 15.0:
                raise RuntimeError("JTC 轨迹超时（goal 已接受但没返回结果）")
            # ⚠️ 这里**不能**用 |q − 最终目标| 做跟随误差保护：
            #    运动途中本来就离终点很远，会误触发。
            #    JTC 内部有自己的 tolerance（已配 0.09 rad trajectory / 0.05 goal）
            #    和 action_execution_timeout，交给它管。
        res = rf.result().result
        self.jtc_code = int(res.error_code)
        self.jtc_msg = res.error_string
        return duration

    def settle(self, vel_tol=0.03, need=8, timeout=5.0):
        t0 = time.monotonic()
        ok = 0
        while time.monotonic() - t0 < timeout:
            time.sleep(0.008)
            if self.dq is None:
                continue
            if np.max(np.abs(self.dq)) < vel_tol:
                ok += 1
                if ok >= need:
                    time.sleep(0.25)
                    return True
            else:
                ok = 0
        return False


# ═════════════════════════════════════════════════════════════════════════════
# 分析
# ═════════════════════════════════════════════════════════════════════════════
def analyze(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    if not rows:
        print("  日志是空的")
        return
    t = np.array([float(r["t_recv"]) for r in rows])
    ts = np.array([float(r["t_stamp"]) for r in rows])
    Q = np.array([[float(r[f"q{i}"]) for i in range(1, 7)] for r in rows])
    QC = np.array([[float(r[f"qc{i}"]) for i in range(1, 7)] for r in rows])

    print()
    print("=" * 74)
    print(f"  日志分析  {path}")
    print("=" * 74)
    print(f"  样本数 {len(rows)}   时长 {t[-1]-t[0]:.2f} s")
    print()

    # ── 实时性 ──
    dt = np.diff(t)
    good = dt[(dt > 0) & (dt < 1.0)]
    print("  ① 接收间隔（控制/通信实时性）")
    if good.size:
        fps = 1.0 / np.median(good)
        print(f"     中位间隔 {np.median(good)*1000:.2f} ms  -> 约 {fps:.1f} Hz")
        print(f"     p1/p99    {np.percentile(good,1)*1000:.2f} / {np.percentile(good,99)*1000:.2f} ms")
        print(f"     最大间隔  {good.max()*1000:.2f} ms")
        print(f"     抖动(std) {good.std()*1000:.3f} ms")
        over = np.sum(good > 0.010)
        print(f"     >10 ms 的间隔 {over} 个 ({100*over/good.size:.2f}%)")
    # 时间戳与接收时间的偏差（ros 时钟 vs 墙钟，看有没有系统性延迟）
    if np.all(ts > 0):
        lag = (t - t[0]) - (ts - ts[0])
        print(f"     时间戳-接收 偏差: 中位 {np.median(lag)*1000:+.2f} ms  "
              f"范围 [{lag.min()*1000:+.1f}, {lag.max()*1000:+.1f}] ms")
    print()

    # ── 跟随误差 ──
    err = QC - Q
    # 运动中的判据：实测 q 在变，或者命令和实测还有差距。
    # 只看 qc 的变化会漏掉"命令已到位、实际还在追"的那一段。
    dq_act = np.max(np.abs(np.diff(Q, axis=0, prepend=Q[:1])), axis=1)
    gap = np.max(np.abs(err), axis=1)
    moving = (dq_act > 1e-5) | (gap > np.radians(0.2))
    print("  ② 跟随误差（q_cmd − q_actual）")
    if moving.sum() > 5:
        e = err[moving]
        print(f"     运动中样本 {moving.sum()}")
        for j in range(6):
            print(f"     joint{j+1}: 中位 {np.degrees(np.median(e[:,j])):+.3f}°  "
                  f"最大 {np.degrees(np.max(np.abs(e[:,j]))):.3f}°")
        print(f"     全轴最大 {np.degrees(np.max(np.abs(e))):.3f}°")
    else:
        print("     （没有检测到运动）")
    print()

    # ── 稳态 ──
    print("  ③ 稳态（最后 1 秒）")
    tail = (t > t[-1] - 1.0) & (np.max(np.abs(np.diff(Q, axis=0, prepend=Q[:1])), axis=1) < 1e-4)
    if tail.sum() > 3:
        print(f"     稳态样本 {tail.sum()}   q 的 std = "
              f"{np.degrees(np.std(Q[tail], axis=0)).round(4)} °")
    else:
        print("     （末尾不够稳定）")
    print()
    print("  ⭐ 末端精度需要目标位姿才能算 —— 交互过程中每次到位都打印过了。")
    print()


# ═════════════════════════════════════════════════════════════════════════════
# 主流程
# ═════════════════════════════════════════════════════════════════════════════
HELP = """  命令：
    x y z r p y         目标位姿（位置 mm，姿态 RPY 度）
    x y z qx qy qz qw   目标位姿（位置 mm，姿态四元数）
    fk                  当前末端位姿
    q                   当前关节角
    home                回安全起始位形 [0 20 20 0 0 0]°
    j3 角度             只改变 J3 的绝对目标（度），其余轴保持上一目标
    zero                回 URDF 真零位（贴限位，只在需要时用）
    speed N             改速度上限（°/s）
    pair x y z r p y    成对双向逼近同一个目标（**测运动学精度要用这个**）
                        从下方逼近一次、从上方逼近一次，取平均 = 无摩擦的位置，
                        两次之差 = 静摩擦滞后
    mark 名字           在日志里插标记
    help / quit

  ⭐ 这套工具的末端默认姿态是 RPY ≈ (90, 0, 118) 度（由 URDF 决定）。
     别一上来就敲 (180,0,0) 那种 —— 大概率姿态不可达。
     正确做法：先 `fk` 看当前位姿，在它基础上改 x/y/z（位置好改），
     姿态先别动。下面的演示位姿都是验证过可达的：

     # 零位       44.9   23.7  173.7   90.0  -0.0  118.1
     122.2   65.5  385.8   90.0  -0.0  118.1      # 前伸
     -124.4  -67.7  594.4   30.0  -0.2  118.2      # 抬高
     41.8   66.4  482.5   70.0  -0.1  148.1        # 偏转
"""


def parse_pose(tokens):
    if len(tokens) == 6:
        x, y, z, r, p, yw = (float(v) for v in tokens)
        return np.array([x, y, z]) / 1000.0, \
               np.asarray(rpy_to_quat(np.radians(r), np.radians(p), np.radians(yw)))
    if len(tokens) == 7:
        x, y, z, qx, qy, qz, qw = (float(v) for v in tokens)
        return np.array([x, y, z]) / 1000.0, np.array([qx, qy, qz, qw])
    return None, None


def decompose_error(kin, q_cmd, q_act):
    """把末端误差按关节拆开：每个关节的偏差单独贡献多少 mm。

    返回 (总误差 mm, 姿态误差 deg, [(关节号, Δq_deg, 该关节贡献的 mm 向量, 大小 mm)])
    """
    p_cmd, qt_cmd = kin.fk(q_cmd)
    p_act, qt_act = kin.fk(q_act)
    dp, da = pose_error(p_cmd, qt_cmd, p_act, qt_act)
    parts = []
    for j in range(6):
        qq = np.array(q_cmd, dtype=float).copy()
        qq[j] = q_act[j]
        pq, _ = kin.fk(qq)
        vec = (pq - p_cmd) * 1000.0
        parts.append((j + 1, np.degrees(q_act[j] - q_cmd[j]), vec, float(np.linalg.norm(vec))))
    return dp * 1000.0, np.degrees(da), parts


def show_decomposition(kin, q_cmd, q_act):
    tot_mm, tot_deg, parts = decompose_error(kin, q_cmd, q_act)
    print("     ── 误差分解（每个关节单独贡献多少末端位移）──")
    for j, dq, vec, mag in sorted(parts, key=lambda x: -x[3]):
        bar = "█" * max(0, int(round(mag * 4)))
        print(f"     joint{j}: Δq={dq:+7.3f}°  -> ({vec[0]:+6.2f},{vec[1]:+6.2f},{vec[2]:+6.2f})"
              f"  |{mag:5.2f}| mm  {bar}")
    # 主犯
    worst = max(parts, key=lambda x: x[3])
    share = 100.0 * worst[3] / tot_mm if tot_mm > 1e-9 else 0.0
    print(f"     主要来源: joint{worst[0]}（{worst[3]:.2f} mm，占 {share:.0f}%）"
          f"  合计 |e|={tot_mm:.2f} mm / {tot_deg:.2f}°")


def show_pose(kin, q, title="当前末端位姿"):
    p, qq = kin.fk(q)
    rpy = quat_to_rpy_deg(qq)
    print(f"  {title}")
    print(f"    位置  x={p[0]*1000:+8.3f}  y={p[1]*1000:+8.3f}  z={p[2]*1000:+8.3f}  mm")
    print(f"    RPY   r={rpy[0]:+8.3f}  p={rpy[1]:+8.3f}  y={rpy[2]:+8.3f}  deg")
    print(f"    四元数 {np.round(qq,6)}")
    return p, qq


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=os.environ.get("HW_ARM_URDF"))
    ap.add_argument("--limits", default="")
    ap.add_argument("--pose", default="", help="单发一条位姿后退出")
    ap.add_argument("--analyze", default="", help="只分析已有日志")
    ap.add_argument("--analyze-j3", nargs=2, metavar=("POSE_CSV", "DRIVER_LOG"),
                    help="离线配对 J3 正反向滑动窗，估计反馈力矩与扣除重力后的余量")
    ap.add_argument("--max-speed", type=float, default=15.0, help="速度上限 °/s（默认 15）")
    ap.add_argument("--max-cart-step", type=float, default=150.0,
                    help="单次命令允许的最大位置变化 mm（默认 150）")
    ap.add_argument("--legacy", action="store_true",
                    help="退回旧的流式 position 命令路径（绕过 JTC，仅供对比/排错）")
    ap.add_argument("--max-jump", type=float, default=90.0,
                    help="单次命令允许的最大**关节角**变化 °（默认 90）。"
                         "防 IK 选到手腕翻转的另一个分支（末端位姿相同、关节角完全不同）")
    ap.add_argument("--log", default="", help="日志路径；留空=自动放到 /tmp")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--tol-pos", type=float, default=2.0, help="到位判定的位置容差 mm（默认 2）")
    ap.add_argument("--tol-rot", type=float, default=1.0, help="到位判定的姿态容差 deg（默认 1）")
    args = ap.parse_args()

    if args.analyze_j3:
        from j3_sliding_torque import analyze_j3
        try:
            analyze_j3(*args.analyze_j3)
        except (OSError, ValueError, KeyError) as exc:
            print(f"❌ J3 离线分析：{exc}")
            return 2
        return 0

    if args.analyze:
        analyze(args.analyze)
        return 0

    if not args.urdf or not os.path.isfile(args.urdf):
        print(f"❌ URDF 不存在: {args.urdf}")
        return 2
    limits = args.limits or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "config", "joint", "joint_limits.yaml")
    kin = Kin(args.urdf, limits)
    print(f"  运动学模型: {args.urdf}")
    print(f"  末端 frame: {EE_FRAME}")

    log_path = args.log
    if not args.no_log and not log_path:
        log_path = time.strftime("/tmp/arm_pose_log_%Y%m%d_%H%M%S.csv")
    logger = Logger(log_path) if log_path else None
    if log_path:
        print(f"  日志: {log_path}")

    LEGACY_STREAM["on"] = bool(args.legacy)
    rclpy.init()
    node = Arm(logger)
    try:
        if not node.wait():
            print("❌ 收不到 /joint_states —— 机械臂驱动起来了吗？")
            return 3
        print()
        show_pose(kin, node.q)
        print()
        print(f"  速度上限 {args.max_speed} °/s   单次最大位移 {args.max_cart_step} mm")
        print(f"  到位判定 位置 {args.tol_pos} mm / 姿态 {args.tol_rot}°")
        print()
        print(HELP)

        def do_move_pre(q_goal, label=""):
            """只走到指定关节角，不做精度报告（给成对逼近的"预偏"用）"""
            try:
                node.move(q_goal, args.max_speed)
                node.settle()
                return True
            except RuntimeError as e:
                print(f"  ❌ {e}")
                return False

        def do_move(tp, tq, label=""):
            # 安全检查
            p_now, _ = kin.fk(node.q)
            jump = np.linalg.norm(tp - p_now) * 1000.0
            if jump > args.max_cart_step:
                print(f"  ❌ 目标离当前位置 {jump:.1f} mm，超过单次上限 "
                      f"{args.max_cart_step} mm。分几步走。")
                return False
            q, ok, res = kin.ik(tp, tq, node.q)
            if not ok:
                bp, bq = kin.fk(q)
                dp, da = pose_error(tp, tq, bp, bq)
                print(f"  ❌ IK 不收敛（6D 残差 {res:.3f}）")
                print(f"     能到的最接近点：位置差 {dp*1000:.1f} mm，"
                      f"姿态差 {np.degrees(da):.1f}°")
                if dp * 1000 > 20:
                    print("     -> 位置不可达：超出臂展，或关节限位挡住了")
                elif np.degrees(da) > 10:
                    print("     -> 姿态不可达：位置还好但朝向做不到。"
                          "先用 fk 看当前位姿，在这个姿态基础上小改位置试试")
                else:
                    print("     -> 差得不多，可能是奇点附近。换个种子或分两步走")
                return False
            for j in range(6):
                if not (kin.LO[j] - 1e-6 <= q[j] <= kin.HI[j] + 1e-6):
                    print(f"  ❌ IK 解 joint{j+1} 超限位")
                    return False
            # ⚠️ 关节空间跳变检查：同一个末端位姿可能有"手腕翻转"的另一个解。
            #    实测 HOME 位姿从零位解过去会得到 joint4=-163°/joint6=+163° 的分支
            #    （末端一样，但 joint4 离下限只剩 6.8°）。
            #    Cartesian 上限（--max-cart-step）管不住这个，必须单独看关节角。
            dq_jump = np.degrees(q - node.q)
            jmax = int(np.argmax(np.abs(dq_jump)))
            if np.max(np.abs(dq_jump)) > args.max_jump:
                print(f"  ⚠️ IK 解要 joint{jmax+1} 转 {dq_jump[jmax]:+.1f}°"
                      f"（> {args.max_jump}°）—— 很可能是**手腕翻转分支**，不是就近解。")
                print(f"     解  = {np.degrees(q).round(1)}")
                print(f"     当前= {np.degrees(node.q).round(1)}")
                print("     换个目标，或先 manual 走到更接近的位形。要强制走加 --max-jump 999")
                return False
            print(f"  IK ok（{label}）  q = {np.degrees(q).round(2)} °")
            try:
                T = node.move(q, args.max_speed)
            except RuntimeError as e:
                print(f"  ❌ {e}")
                return False
            if not node.settle():
                print("  ⚠️ 5 秒内没完全静止")
            # 到位精度
            ap_, aq_ = kin.fk(node.q)
            dp, da = pose_error(tp, tq, ap_, aq_)
            print(f"  ✅ 用时 {T:.1f} s")
            if getattr(node, "jtc_code", 0) != 0:
                print(f"     ⚠️ JTC 返回错误码 {node.jtc_code}: {node.jtc_msg}")
            elif getattr(node, "jtc_msg", ""):
                print(f"     JTC: {node.jtc_msg}")
            print(f"     位置误差 {dp*1000:+7.3f} mm   "
                  f"姿态误差 {np.degrees(da):+7.3f} °   "
                  f"{'✅' if dp*1000 <= args.tol_pos and np.degrees(da) <= args.tol_rot else '⚠️ 超容差'}")
            show_decomposition(kin, q, node.q)
            return True

        # 单发模式
        if args.pose:
            tp, tq = parse_pose(args.pose.split())
            if tp is None:
                print("❌ --pose 要有 6 或 7 个数")
                return 2
            do_move(tp, tq, "单发")
            return 0

        # 交互
        while True:
            try:
                line = input("\n> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            tok = line.split()
            cmd = tok[0].lower()
            if cmd in ("quit", "exit", "q!"):
                break
            if cmd == "help":
                print(HELP)
            elif cmd == "fk":
                show_pose(kin, node.q)
            elif cmd == "q":
                print(f"  q = {np.degrees(node.q).round(3)} °")
            elif cmd in ("home", "zero"):
                # ⚠️ 走**关节空间**，不绕 IK —— 绕 IK 可能选到另一个解
                #    （同样的末端位姿、不同的关节角）。
                #    home = 安全起始位形（远离限位），zero = URDF 真零位（贴限位）。
                q_goal = (np.zeros(6) if cmd == "zero"
                          else np.radians(HOME_Q_DEG))
                try:
                    T = node.move(q_goal, args.max_speed)
                    node.settle()
                    print(f"  ✅ {'回零位' if cmd == 'zero' else '回到安全起始位形'}"
                          f"（{T:.1f} s）  q = {np.degrees(node.q).round(2)} °")
                    show_pose(kin, node.q)
                except RuntimeError as e:
                    print(f"  ❌ {e}")
            elif cmd == "j3":
                try:
                    if len(tok) != 2:
                        raise ValueError("用法: j3 25（绝对角度，单位 °）")
                    angle = np.radians(float(tok[1]))
                    if not kin.LO[2] <= angle <= kin.HI[2]:
                        raise ValueError("J3 目标超出关节限位")
                    if not np.isfinite(args.max_speed) or args.max_speed <= 0:
                        raise ValueError("请先用 speed 设置有限正速度")
                    if node.jtc_code != 0 or time.monotonic() - node.last > 0.2:
                        raise ValueError("上次轨迹失败或反馈过期，请核对关节状态后再测试")
                    goal = node.cmd.copy()
                    if np.max(np.abs(goal - node.q)) > 0.05:
                        raise ValueError("实测与上一目标偏差超过到位容差，请先确认起始位形")
                    if abs(np.degrees(angle - goal[2])) > min(10.0, args.max_jump):
                        raise ValueError("J3 单轴试验每次最多 10°，并受 --max-jump 限制")
                    goal[2] = angle
                    duration = node.move(goal, args.max_speed)
                    if node.jtc_code != 0:
                        raise RuntimeError(node.jtc_msg or f"JTC 错误码 {node.jtc_code}")
                    settled = node.settle()
                    print(f"  J3 目标 {np.degrees(angle):.2f}°，实测 {np.degrees(node.q[2]):.2f}°，"
                          f"轨迹 {duration:.2f} s，{'已静止' if settled else '等待静止超时'}")
                except (ValueError, RuntimeError) as e:
                    print(f"  ❌ {e}")
            elif cmd == "pair":
                # 成对双向逼近：同一个目标，一次从"下方"上来，一次从"上方"下来。
                # 静摩擦在两次里符号相反 -> 取平均就等于"无摩擦"的位置，
                # 两次之差就是静摩擦滞后本身。
                # ⚠️ 这才是测**运动学精度**的正确做法 ——
                #    单向逼近测出来的是"运动学 + 摩擦"，混在一起分不开。
                if len(tok) < 7:
                    print("  用法: pair x y z r p y")
                    continue
                tp_, tq_ = parse_pose(tok[1:])
                if tp_ is None:
                    print("  ❌ 要有 6 个数")
                    continue
                q_pair, ok_pair, res_pair = kin.ik(tp_, tq_, node.q)
                if not ok_pair:
                    print(f"  ❌ IK 不收敛（{res_pair:.3f}）")
                    continue
                bias = np.radians([0.0, 3.0, 3.0, 3.0, 3.0, 3.0])   # 预偏量
                res = {}
                for tag_, sgn in (("从下方逼近", -1.0), ("从上方逼近", +1.0)):
                    q_pre = q_pair + sgn * bias
                    print(f"  ── {tag_} ──")
                    if not do_move_pre(q_pre, f"预偏 {sgn:+.0f}"):
                        break
                    try:
                        node.move(q_pair, args.max_speed)
                        node.settle()
                    except RuntimeError as e:
                        print(f"  ❌ {e}")
                        break
                    ap_, aq_ = kin.fk(node.q)
                    dp_, da_ = pose_error(tp_, tq_, ap_, aq_)
                    print(f"     位置误差 {dp_*1000:+7.3f} mm   姿态误差 {np.degrees(da_):+7.3f}°"
                          f"   q偏差 {np.degrees(node.q - q_pair).round(3)}")
                    res[tag_] = (np.array(ap_) * 1000.0, np.degrees(da_))
                if len(res) == 2:
                    a = res["从下方逼近"][0]; b = res["从上方逼近"][0]
                    mid = (a + b) / 2.0
                    hyst = np.linalg.norm(a - b)
                    print()
                    print(f"  ⭐ 无摩擦估计（两次平均）: 位置误差 {np.linalg.norm(mid - tp_*1000):.3f} mm")
                    print(f"  ⭐ 静摩擦滞后（两次之差）: {hyst:.3f} mm"
                          f"   {'✅ 小' if hyst < 2 else '⚠️ 大，说明静摩擦主导'}")
            elif cmd == "speed":
                try:
                    args.max_speed = float(tok[1])
                    print(f"  速度上限 = {args.max_speed} °/s")
                except (IndexError, ValueError):
                    print("  用法: speed 10")
            elif cmd == "mark":
                node.tag = "_".join(tok[1:]) or "mark"
                print(f"  标记: {node.tag}")
                # 打几帧带标记的样本（spin 在后台线程，这里只等一会儿）
                time.sleep(0.1)
                node.tag = ""
            else:
                # 当成位姿
                tp, tq = parse_pose(tok)
                if tp is None:
                    print("  ❌ 看不懂。6 个数（x y z r p y）或 7 个数（x y z qx qy qz qw）")
                    continue
                do_move(tp, tq)
    finally:
        node.stop_spin()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if logger is not None:
            n = logger.close()
            print()
            print(f"  日志已写 {n} 个样本 -> {log_path}")
            print(f"  分析: python3 {os.path.basename(__file__)} --analyze {log_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
