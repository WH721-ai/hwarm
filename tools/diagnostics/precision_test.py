#!/usr/bin/env python3
"""运动学精度测试 —— 量化"位置控制"到底能走多准

═══════════════════════════════════════════════════════════════════════════
测三件事（都由本脚本自己测量，不需要外部传感器）
═══════════════════════════════════════════════════════════════════════════
  A. 静态定位误差   命令 q_target -> 等稳定 -> |q_实测 − q_目标|
                    → 这衡量的是 **关节环 + 传动 + 关节柔性** 的综合
  B. 重复定位精度   同一个目标，从 N 个不同方向接近，测每次落点的散布
                    → 这是**机械重复性**，与标定无关（标定误差是"准"，重复性是"稳"）
  C. 笛卡尔精度     用 FK 把"目标 q" 和 "实测 q" 各自算成末端位姿再比
                    → 得到实际的位置/姿态误差（mm / °）

  ⚠️ 重要区分：
     · **重复性**（B）只取决于机械与摩擦，改代码改不动它
     · **准确性**（C）还叠加了 URDF 的连杆长度/零位误差，那要靠标定
     · 所以 B 好 C 差 ⇒ 该做标定；B 差 ⇒ 该修机械或降速

═══════════════════════════════════════════════════════════════════════════
安全
═══════════════════════════════════════════════════════════════════════════
  · 起点取实测 /joint_states，不会跳变（min-jerk 缓动）
  · 限位检查：任何目标超限直接拒绝，一个命令都不发
  · 默认只走小范围（±10° 以内），不碰零位、不靠近限位
  · 全程速度很慢（默认 4 s 走 10°）

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
  source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

  # 先让机械臂到一个安全位形（只启动 joint_state_broadcaster +
  # hw_arm_forward_position_controller，重力补偿开着）
  ros2 launch hw_arm_bringup hw_arm.launch.py \\
      use_fake_hardware:=false can_interface:=can0 rviz:=false \\
      controllers:=joint_state_broadcaster,hw_arm_forward_position_controller \\
      gravity_compensation:=true gravity_dry_run:=false \\
      gravity_scale:=1.29 gravity_trim:="-0.055 -0.300 0.076 -0.006 -0.125 -0.111" \\
      return_to_zero:=false

  # 摆到工作位形
  python3 $HW_ARM_SCRIPTS/goto_pose.py --deg 0 30 25 0 0 0 --time 10

  # 跑精度测试（三组）
  python3 $HW_ARM_DIAGNOSTICS/precision_test.py --all

  # 只测重复性，每个点接近 5 次
  python3 $HW_ARM_DIAGNOSTICS/precision_test.py --repeat --trials 5

  # 指定测试位形
  python3 $HW_ARM_DIAGNOSTICS/precision_test.py --base-deg 0 40 30 0 0 0
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
CMD_TOPIC = "/hw_arm_forward_position_controller/commands"
RAD2DEG = 180.0 / math.pi


def _need_rclpy():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray
        return rclpy, Node, JointState, Float64MultiArray
    except ImportError:
        print("❌ 找不到 rclpy —— 先 source env.sh")
        sys.exit(2)


rclpy, Node, JointState, Float64MultiArray = _need_rclpy()


# ─────────────────────────────────────────────────────────────────────────────
def load_model(urdf):
    """载入 Pinocchio 模型（同时拿限位和 FK）。"""
    try:
        import pinocchio as pin
    except ImportError:
        print("❌ 找不到 pinocchio（apt install ros-jazzy-pinocchio）")
        sys.exit(2)
    m = pin.buildModelFromUrdf(urdf)
    d = m.createData()
    fid = m.getFrameId("tool0")
    if fid >= len(m.frames):
        print("❌ URDF 里没有 tool0 这个 frame")
        sys.exit(2)
    return pin, m, d, fid


def fk(pin, m, d, fid, q):
    """q (6,) -> 4x4 T_base_tool0"""
    pin.forwardKinematics(m, d, q)
    pin.updateFramePlacements(m, d)
    T = np.eye(4)
    T[:3, :3] = d.oMf[fid].rotation
    T[:3, 3] = d.oMf[fid].translation
    return T


def pose_err(Ta, Tb):
    """Ta 相对 Tb 的误差：平移（m）、旋转（°）。"""
    dt = float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]))
    c = (np.trace(Ta[:3, :3].T @ Tb[:3, :3]) - 1.0) / 2.0
    dR = math.degrees(math.acos(max(-1.0, min(1.0, c))))
    return dt, dR


# ─────────────────────────────────────────────────────────────────────────────
class Arm(Node):
    def __init__(self):
        super().__init__("precision_test")
        self.q = None
        self.dq = None
        self.t_last = 0.0
        self.create_subscription(JointState, "/joint_states", self._cb, 50)
        self.pub = self.create_publisher(Float64MultiArray, CMD_TOPIC, 10)

    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        self.q = np.array([msg.position[idx[j]] for j in JOINTS], dtype=float)
        self.dq = (np.array([msg.velocity[idx[j]] for j in JOINTS], dtype=float)
                   if len(msg.velocity) == len(msg.name) else np.zeros(6))
        self.t_last = time.monotonic()

    def age(self):
        """距上一帧 /joint_states 多久（秒）。None = 从没收到过。"""
        return None if self.q is None else time.monotonic() - self.t_last

    def wait_state(self, timeout=20.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.q is not None and (time.monotonic() - self.t_last) < 0.3:
                return True
        return False

    def _send(self, q):
        m = Float64MultiArray()
        m.data = [float(x) for x in q]
        self.pub.publish(m)

    def move(self, goal, duration):
        """min-jerk 缓动到 goal（与 goto_pose.py 同一套）。"""
        rclpy.spin_once(self, timeout_sec=0.05)
        q0 = self.q.copy()
        period = 1.0 / 100.0
        t0 = time.monotonic()
        k = 0
        while True:
            a = min(1.0, (time.monotonic() - t0) / max(duration, 1e-3))
            s = 10 * a**3 - 15 * a**4 + 6 * a**5
            self._send(q0 + (goal - q0) * s)
            k += 1
            if a >= 1.0:
                break
            rem = t0 + k * period - time.monotonic()
            rclpy.spin_once(self, timeout_sec=max(1e-3, min(rem, period))
                            if rem > 0 else 1e-3)
        # 收尾：再确认几次已到
        for _ in range(3):
            self._send(goal)
            rclpy.spin_once(self, timeout_sec=period)

    def settle(self, quiet_s=0.8, timeout=8.0, min_wait=0.4):
        """等到位置稳下来；返回 (q, 用时)。

        ⚠️ 为什么要有 min_wait 和断流检测：
           早期版本 quiet_s=0.4、且不检查 /joint_states 时效。一旦
           joint_states 断流（或还没开始动），self.q 就**冻住不变**，
           settle 会在 0.4 s 后"成功"返回一个根本没动过的位置 ——
           于是整轮测试的输出都是同一个数，看起来像"精度极好"。
           现在：至少等 min_wait，且断流超过 0.5 s 直接抛异常。
        """
        t0 = time.monotonic()
        last_change = t0
        prev = self.q.copy()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            a = self.age()
            if a is None or a > 0.5:
                raise RuntimeError(
                    f"/joint_states 断流（已 {a if a is None else round(a,2)} s 没新帧）"
                    "—— 机械臂状态不可信，停止测试")
            if np.max(np.abs(self.q - prev)) > 2e-4:
                last_change = time.monotonic()
                prev = self.q.copy()
            elif (time.monotonic() - last_change > quiet_s
                  and time.monotonic() - t0 > min_wait):
                break
        return self.q.copy(), time.monotonic() - t0

    def move_and_verify(self, goal, duration, tag, min_actual_deg=0.1):
        """走一段，然后**确认真的动了**；没动就直接报错。

        返回 (q_meas, 实际变化的度数)。
        """
        q_before = self.q.copy()
        self.move(goal, duration)
        q_meas, _ = self.settle()
        moved = float(np.max(np.abs(q_meas - q_before))) * RAD2DEG
        commanded = float(np.max(np.abs(goal - q_before))) * RAD2DEG
        if commanded > 0.5 and moved < max(min_actual_deg, 0.05 * commanded):
            raise RuntimeError(
                f"{tag}：命令走 {commanded:.2f}°，实际只动 {moved:.3f}°。"
                "说明控制器没在跟随 —— 查：控制器是否还 active、"
                "/joint_states 是否在更新、硬件是否 fault_latched")
        return q_meas, moved


# ─────────────────────────────────────────────────────────────────────────────
def check_limits(q, lo, hi, tag):
    bad = [(i, q[i], lo[i], hi[i]) for i in range(6) if not (lo[i] <= q[i] <= hi[i])]
    if bad:
        print(f"  ❌ {tag} 超限，拒绝执行：")
        for i, v, l, h in bad:
            print(f"       joint{i+1}: {v*RAD2DEG:+.1f}° 不在 "
                  f"[{l*RAD2DEG:+.1f}, {h*RAD2DEG:+.1f}]")
        return False
    return True


def fmt_q(q):
    return "[" + " ".join(f"{v*RAD2DEG:+7.2f}" for v in q) + "]"


# ─────────────────────────────────────────────────────────────────────────────
def test_static(node, pin, m, d, fid, base, amp_deg, dur):
    """A. 静态定位误差：从 base 出发到 base±amp，各停稳后测误差。"""
    print("\n" + "═" * 70)
    print(" A. 静态定位误差（命令 vs 实测）")
    print("═" * 70)
    rows = []
    for axis in (1, 2):                      # 只测 joint2 / joint3（带重力）
        for sign in (+1, -1):
            goal = base.copy()
            goal[axis] += sign * math.radians(amp_deg)
            q_before = node.q.copy()
            node.move(goal, dur)
            q_meas, t_settle = node.settle()
            moved = float(np.max(np.abs(q_meas - q_before))) * RAD2DEG
            cmd = float(np.max(np.abs(goal - q_before))) * RAD2DEG
            if cmd > 0.5 and moved < 0.05 * cmd:
                print(f"  [FAIL] joint{axis+1} {sign:+d}{amp_deg:.0f}deg: "
                      f"commanded {cmd:.2f}deg, actually moved {moved:.3f}deg")
                raise RuntimeError(
                    "arm did not follow the command. Check: is "
                    "hw_arm_forward_position_controller still active? Is "
                    "/joint_states updating? Any fault_latched in bringup log?")

            err = (q_meas - goal) * RAD2DEG
            T_cmd = fk(pin, m, d, fid, goal)
            T_meas = fk(pin, m, d, fid, q_meas)
            dt, dR = pose_err(T_meas, T_cmd)

            rows.append((axis, sign, err, dt, dR, t_settle))
            # ⚠️ err 已经是**度**，不能再用 fmt_q（那个函数会把弧度转度）。
            #    早期版本写成 fmt_q(err)，于是 -13.54° 显示成 -775.8°，
            #    白白浪费了一轮排查。
            err_txt = "[" + " ".join(f"{v:+7.2f}" for v in err) + "]"
            print(f"  joint{axis+1} {sign:+d}{amp_deg:.0f}°  "
                  f"关节误差 {err_txt} °   "
                  f"末端 {dt*1000:5.1f} mm / {dR:4.2f}°   "
                  f"(稳定 {t_settle:.1f}s)")

    print("\n  小结：")
    jerr = np.array([r[2] for r in rows])
    print(f"    joint2 误差 RMS {np.sqrt((jerr[:,1]**2).mean())*1000:5.2f} mrad "
          f"({np.sqrt((jerr[:,1]**2).mean()):5.3f}°)")
    print(f"    joint3 误差 RMS {np.sqrt((jerr[:,2]**2).mean())*1000:5.2f} mrad "
          f"({np.sqrt((jerr[:,2]**2).mean()):5.3f}°)")
    print(f"    末端位置误差 均值 {np.mean([r[3] for r in rows])*1000:5.1f} mm "
          f"最大 {np.max([r[3] for r in rows])*1000:5.1f} mm")
    return rows


def test_repeat(node, pin, m, d, fid, base, amp_deg, trials, dur):
    """B. 重复定位精度：同一点，从不同方向接近，测落点散布。"""
    print("\n" + "═" * 70)
    print(f" B. 重复定位精度（同一目标，从 {trials} 个方向接近）")
    print("═" * 70)
    target = base.copy()
    target[2] += math.radians(amp_deg)        # 目标：joint3 抬起 amp

    landings = []
    dirs = [(+1, +1), (+1, -1), (-1, +1), (-1, -1), (+1, 0), (-1, 0)]
    for k in range(trials):
        s2, s3 = dirs[k % len(dirs)]
        approach = target.copy()
        approach[1] += s2 * math.radians(6.0)
        approach[2] += s3 * math.radians(6.0)
        q_before = node.q.copy()
        node.move(approach, dur)               # 先到偏离点
        node.move(target, dur * 0.6)           # 再回到目标
        q_meas, _ = node.settle()
        _moved = float(np.max(np.abs(q_meas - q_before))) * RAD2DEG
        _cmd = float(np.max(np.abs(target - q_before))) * RAD2DEG
        if _cmd > 0.5 and _moved < 0.05 * _cmd:
            raise RuntimeError(
                f"trial {k+1}: arm did not follow (commanded {_cmd:.2f}deg, "
                f"moved {_moved:.3f}deg)")
        landings.append(q_meas)
        print(f"  第 {k+1} 次（从 {s2:+d}/{s3:+d} 方向）："
              f"q2={q_meas[1]*RAD2DEG:+7.3f}° q3={q_meas[2]*RAD2DEG:+7.3f}°")

    L = np.array(landings)
    spread_q = (L.max(axis=0) - L.min(axis=0)) * RAD2DEG
    print("\n  落点散布（最大 − 最小）：")
    print(f"    关节 {fmt_q(spread_q)} °")

    Ts = [fk(pin, m, d, fid, q) for q in L]
    P = np.array([T[:3, 3] for T in Ts])
    spread_xyz = (P.max(axis=0) - P.min(axis=0)) * 1000
    center = P.mean(axis=0)
    radial = np.linalg.norm(P - center, axis=1)
    print(f"    末端 XYZ 散布 [{spread_xyz[0]:.2f} {spread_xyz[1]:.2f} "
          f"{spread_xyz[2]:.2f}] mm")
    print(f"    末端到中心的距离 均值 {radial.mean()*1000:.2f} mm "
          f"最大 {radial.max()*1000:.2f} mm")
    print(f"    ⇒ **重复定位精度 ≈ {radial.max()*1000:.1f} mm**")
    return L


def test_cartesian(node, pin, m, d, fid, base, cart_mm, dur):
    """C. 笛卡尔精度：目标位姿 -> IK -> 执行 -> FK 复核。"""
    print("\n" + "═" * 70)
    print(f" C. 笛卡尔精度（沿 base 的 y 方向平移 {cart_mm} mm）")
    print("═" * 70)
    T0 = fk(pin, m, d, fid, base)
    print(f"  起点 tool0 = [{T0[0,3]:+.4f} {T0[1,3]:+.4f} {T0[2,3]:+.4f}] m")

    goals = []
    for dy_mm in (+float(cart_mm), -float(cart_mm)):
        T = T0.copy()
        T[1, 3] += dy_mm / 1000.0
        goals.append((dy_mm, T))

    rows = []
    for dy_mm, T_target in goals:
        # 用 Pinocchio 的 IK（以当前位形为种子 —— 我们自己的 ik_selection 也是这样）
        q_seed = node.q.copy()
        q_sol = q_seed.copy()
        lo_ = m.lowerPositionLimit
        hi_ = m.upperPositionLimit
        ok = False
        for it in range(200):
            pin.computeJointJacobians(m, d, q_sol)
            pin.updateFramePlacements(m, d)
            T_cur = fk(pin, m, d, fid, q_sol)
            err = pin.log6(pin.SE3(T_cur).inverse() * pin.SE3(T_target)).vector
            J = np.asarray(pin.computeFrameJacobian(
                m, d, q_sol, fid, pin.ReferenceFrame.LOCAL))
            lam = 1e-3
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
            # ⚠️ 必须夹到限位内：否则 DLS 会给"位置对但关节超限"的解 ——
            #    实测在 cond=230 的位形下，横移 30 mm 会让 joint1 转 19°、
            #    joint4 转 58°、joint6 转 -56°，而且**超出 joint4 的上限**。
            q_sol = np.clip(q_sol + dq, lo_, hi_)
            if np.linalg.norm(err[:3]) < 1e-5 and np.linalg.norm(err[3:]) < 1e-4:
                ok = True
                break

        T_sol = fk(pin, m, d, fid, q_sol)
        res_mm = np.linalg.norm(T_sol[:3, 3] - T_target[:3, 3]) * 1000
        in_lim = all(lo_[i] - 1e-9 <= q_sol[i] <= hi_[i] + 1e-9 for i in range(6))
        max_dq = math.degrees(np.max(np.abs(q_sol - q_seed)))
        if not ok or res_mm > 0.5 or not in_lim or max_dq > 45.0:
            why = ("不收敛" if not ok else
                   f"残差 {res_mm:.2f} mm" if res_mm > 0.5 else
                   "解超出关节限位" if not in_lim else
                   f"解离种子太远（最大 {max_dq:.1f}°）—— 位形接近奇异")
            print(f"  ⚠️ dy={dy_mm:+6.1f} mm 的 IK 被拒绝：{why}，跳过这一段")
            print("     → 换个 --base-deg（条件数更好的位形）再试")
            continue

        q_before = node.q.copy()
        node.move(q_sol, dur)
        q_meas, _ = node.settle()
        _moved = float(np.max(np.abs(q_meas - q_before))) * RAD2DEG
        _cmd = float(np.max(np.abs(q_sol - q_before))) * RAD2DEG
        if _cmd > 0.5 and _moved < 0.05 * _cmd:
            raise RuntimeError(
                f"dy={dy_mm:+.1f} mm: arm did not follow the IK solution "
                f"(commanded {_cmd:.2f}deg, moved {_moved:.3f}deg)")
        T_meas = fk(pin, m, d, fid, q_meas)
        dt, dR = pose_err(T_meas, T_target)
        dt_seed, dR_seed = pose_err(fk(pin, m, d, fid, q_sol), T_target)
        rows.append((dy_mm, dt, dR))
        print(f"  dy={dy_mm:+6.1f} mm  IK 残差 {dt_seed*1000:.3f} mm  "
              f"→ 实测末端误差 {dt*1000:5.2f} mm / {dR:4.2f}°")

    if rows:
        print(f"\n  ⇒ **笛卡尔位置误差 均值 "
              f"{np.mean([r[1] for r in rows])*1000:.1f} mm**")
    return rows


# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default="",
                    help="URDF 路径（默认用 $HW_ARM_URDF）")
    # ⚠️ 默认位形为什么是 0/45/35/0/45/0 而不是 0/30/25/0/0/0：
    #    实测 cond(J)：
    #        [0,30,25,0, 0,0]                      230.7  ← 接近奇异
    #        [0,45,35,0, 0,0]                      116.8
    #        [0,45,35,0,45,0]                      25.5   ← 用这个
    #    在 230 的条件下做笛卡尔 IK，为了横移 30 mm 会让
    #    joint1 转 19°、joint4 转 58°、joint6 转 -56° —— 而且**会超限**。
    #    换成 25.5 后同样的目标只需 10~15°，5 次迭代收敛。
    ap.add_argument("--base-deg", nargs=6, type=float,
                    default=[0, 45, 35, 0, 45, 0],
                    help="测试基准位形（度），默认 0 45 35 0 45 0（条件数好）")
    ap.add_argument("--amp-deg", type=float, default=8.0,
                    help="静态测试的关节偏移量（度），默认 8")
    ap.add_argument("--cart-mm", type=float, default=30.0,
                    help="笛卡尔测试的平移量（mm），默认 30")
    ap.add_argument("--dur", type=float, default=5.0,
                    help="每次运动的时长（秒），默认 5")
    ap.add_argument("--trials", type=int, default=6,
                    help="重复性测试的次数，默认 6")
    ap.add_argument("--all", action="store_true", help="跑 A+B+C 全部")
    ap.add_argument("--static", action="store_true", help="只跑 A")
    ap.add_argument("--repeat", action="store_true", help="只跑 B")
    ap.add_argument("--cart", action="store_true", help="只跑 C")
    args = ap.parse_args()

    if not (args.all or args.static or args.repeat or args.cart):
        args.all = True

    import os
    urdf = args.urdf or os.environ.get("HW_ARM_URDF", "")
    if not urdf or not os.path.isfile(urdf):
        print(f"❌ 找不到 URDF：{urdf!r}（设 $HW_ARM_URDF 或 --urdf）")
        return 2

    pin, m, d, fid = load_model(urdf)
    lo = m.lowerPositionLimit.copy()
    hi = m.upperPositionLimit.copy()
    base = np.radians(np.array(args.base_deg, dtype=float))

    if not check_limits(base, lo, hi, "基准位形"):
        return 2

    # 位形条件数 —— 太差的话笛卡尔测试没意义
    pin.computeJointJacobians(m, d, base)
    pin.updateFramePlacements(m, d)
    Jb = np.asarray(pin.computeFrameJacobian(
        m, d, base, fid, pin.ReferenceFrame.LOCAL))
    cond = float(np.linalg.cond(Jb))
    print(f"基准位形的雅可比条件数 cond(J) = {cond:.1f}")
    if cond > 100:
        print(f"  ⚠️ 条件数偏高（>100 就不好解 IK）。建议换 --base-deg，"
              "比如 0 45 35 0 45 0（cond≈25）")

    rclpy.init()
    node = Arm()
    try:
        if not node.wait_state():
            print("❌ 收不到 /joint_states —— bringup 起了吗？")
            return 2
        # 先用当前实测位形做基准，避免命令跳变
        print(f"当前实测 [deg] {fmt_q(node.q)}")
        print(f"目标基准 [deg] {fmt_q(base)}")

        print("\n先走到基准位形（%.1f s）..." % args.dur)
        if not check_limits(base, lo, hi, "基准位形"):
            return 2
        try:
            cur, _ = node.move_and_verify(base, args.dur, "goto base pose")
        except RuntimeError as e:
            print(f"\n[FAIL] {e}")
            return 1
        if np.max(np.abs(cur - base)) > math.radians(3.0):
            print(f"⚠️ 到基准位形后偏差 >3°，实测 {fmt_q(cur)}")
            print("   可能是被挡住 / 重力补偿不够 / 限位。先排查再测精度。")

        try:
            if args.all or args.static:
                test_static(node, pin, m, d, fid, base, args.amp_deg, args.dur)
            if args.all or args.repeat:
                test_repeat(node, pin, m, d, fid, base, args.amp_deg,
                            args.trials, args.dur)
            if args.all or args.cart:
                test_cartesian(node, pin, m, d, fid, base, args.cart_mm,
                               args.dur)
        except RuntimeError as e:
            print("\n" + "=" * 70)
            print("ABORTED - the numbers from this run are NOT trustworthy")
            print("=" * 70)
            print(f"  {e}")
            return 1

        print("\n回到基准位形 ...")
        node.move(base, args.dur)
        node.settle()

    finally:
        node.destroy_node()
        rclpy.shutdown()

    print("\n" + "═" * 70)
    print(" 判据参考")
    print("═" * 70)
    print("  关节静态误差   < 2 mrad (0.11°)   优秀；< 5 mrad 可接受")
    print("  重复定位精度   < 2 mm              优秀；< 5 mm 可接受")
    print("  笛卡尔位置误差 < 5 mm              优秀；< 10 mm 可接受")
    print("\n  ⚠️ 若重复性好但笛卡尔误差大 ⇒ 该做标定（URDF 连杆长/零位）")
    print("  ⚠️ 若重复性本身就差     ⇒ 机械问题（摩擦/背隙），标定救不了")
    return 0


if __name__ == "__main__":
    sys.exit(main())
