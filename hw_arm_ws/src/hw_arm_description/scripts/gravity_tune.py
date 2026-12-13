#!/usr/bin/env python3
"""重力补偿参数实测标定 —— 走 D-最优位形，读 effort，拟合 gravity_scale / gravity_trim

════════════════════════════════════════════════════════════════════════════
它解决什么问题
════════════════════════════════════════════════════════════════════════════
用 URDF 标称参数做重力补偿，形状是对的（joint2 相关 0.99 / joint3 0.98），
但**幅度系统性偏小**（逐轴拟合出的 scale 是 1.24 ~ 1.86）。硬件侧只有两个旋钮：

    gravity_scale : 一个标量，同时乘 6 轴的 g(q)     范围 [0, 1.5]
    gravity_trim  : 6 个常数，直接加在前馈上

本脚本在真机上量出这两个参数该取多少。

════════════════════════════════════════════════════════════════════════════
为什么必须在"自由位形"上量（关键物理）
════════════════════════════════════════════════════════════════════════════
稳态时：τ_motor = kp·(q_cmd − q) + τ_ff ，而 q_cmd = q 时只剩 τ_ff。

零位（所有关节 0°）时机械臂**贴着机械下限**（实测 joint2 距下限 0.41°、
joint3 距 1.71°），结构把重量托住了 —— 电机几乎不出力，effort ≈ 0，
而模型说 g(0) = [0, 2.27, 3.95, ...]。**在那儿量出来的全是假的。**

只有在自由位形上，effort 才真的等于重力需求。

════════════════════════════════════════════════════════════════════════════
位形怎么挑（这个不能随便）
════════════════════════════════════════════════════════════════════════════
三个条件：
  ① 离硬限位 ≥ 10°
  ② 位形分散 —— 让 [g(q), 1] 设计矩阵条件数小，否则 scale 和 trim 互相抵消
  ③ 避开 g 的过零点附近（joint2 67.3°、joint3 76.5°），那儿 |g|≈0 测不到

默认用的是 D-最优算出来的 6 个位形（条件数 joint2 2.00 / joint3 2.09），
在 "离限位 ≥10°" 的网格里搜出来的。详见 POSE_SETS。

════════════════════════════════════════════════════════════════════════════
必须抖动（2026-11-26 现场教训，别省）
════════════════════════════════════════════════════════════════════════════
不抖动时整体 rms 0.600，抖动后 0.415 —— 多出来的 ~0.55 N·m 全是**静摩擦死区**。
所以每个位形做**成对双向**抖动（+amp 和 −amp 各一个样本），
静摩擦在两侧等值反向，取中点就把它消掉。

════════════════════════════════════════════════════════════════════════════
用法
════════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # ① 先空跑，只打印位形，不动机械臂
    python3 gravity_tune.py --dry-run

    # ② 确认位形都能到、不撞东西之后，实测
    python3 gravity_tune.py

    # ③ 用自定义位形（q2,q3 度，其余关节固定 0）
    python3 gravity_tune.py --poses "20,20  40,40  80,60  150,20"

⚠️ 运行前提：
    · 机械臂**已经使能**，重力补偿**已经开着**（本脚本只发位置命令，不负责使能）
    · 建议先跑 gravity_verify.py --model urdf 确认臂能稳稳停在自由位形
    · 手放在急停旁

════════════════════════════════════════════════════════════════════════════
输出
════════════════════════════════════════════════════════════════════════════
    · 拟合出的 gravity_scale / gravity_trim（可直接粘进 launch）
    · 拟合前/后的残差对比
    · 留出位形的交叉验证残差（判断这组参数是真收敛还是过拟合）
    · --out 指定时写一份 yaml
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
except ImportError:
    print("❌ 找不到 rclpy —— 先 source env.sh")
    sys.exit(2)

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
CMD_TOPIC = "/hw_arm_forward_position_controller/commands"

# 位置环增益（config/control/control_gains.yaml，硬件插件 kp1..kp6）
KP = np.array([70.0, 70.0, 70.0, 60.0, 10.0, 10.0])

# ⚠️ gravity_scale 的硬件上限（代码里 clamp 到 [0, 1.5]）
SCALE_MAX = 1.5

# ─────────────────────────────────────────────────────────────────────────────
# 位形集
# ─────────────────────────────────────────────────────────────────────────────
# 默认：D-最优 6 位形。在"joint2 ∈ [15,165]、joint3 ∈ [10,150]、步长 5°"的网格里
# 贪心搜索，使 [g2(q),1] 与 [g3(q),1] 的条件数最小。实测结果：
#     cond(joint2) = 2.00    cond(joint3) = 2.09
#     g2 跨度 −3.57 ~ +1.99 N·m   g3 跨度 −1.81 ~ +4.02 N·m
# 只有 joint2/joint3 参与变化，其余关节固定在 0（它们对 g 的贡献本就小，
# 而且常数部分会被 gravity_trim 吸收）。
POSE_SETS = {
    "dopt": [
        (15.0, 10.0),
        (70.0, 140.0),
        (75.0, 150.0),
        (80.0, 145.0),
        (80.0, 150.0),
        (150.0, 20.0),
    ],
    # 保守版：q2 ≤ 85°，并且保证 **1.5×|g| ≤ 70%·tau_limit**，
    # 这样即使 scale 顶到上限 1.5，前馈也不会被 tau_limit 削掉
    # （削掉之后测出来的 effort 就不是重力的真实需求了，拟合会歪）。
    # cond(j2)=2.61  cond(j3)=2.63，仍然健康。
    #
    # ⚠️ 曾经想用 (20,140) 这种"拉满"的位形，但它在 joint2 上需要 8.65 N·m，
    #    scale=1.35 时就超 tau_limit=10 了 —— 所以换掉了。
    "safe": [
        (20.0, 10.0),
        (65.0, 145.0),
        (75.0, 140.0),
        (80.0, 145.0),
        (80.0, 150.0),
        (85.0, 150.0),
    ],
}


def move_duration(dq, min_time, max_speed_deg):
    """按"峰值速度上限"算这段该走多久。

    五次多项式缓动 s(a)=10a³−15a⁴+6a⁵ 的峰值斜率是 1.875（在 a=0.5），
    所以 峰值角速度 = 1.875·|Δq| / T，反推出 T = 1.875·|Δq| / v_max。
    """
    dq_max = float(np.max(np.abs(dq)))
    if max_speed_deg <= 0:
        return min_time
    need = 1.875 * dq_max / np.radians(max_speed_deg)
    return max(min_time, need)


def poses_deg_to_q(poses_deg):
    """[(q2,q3) 度] -> 6 维 q（弧度），其余关节 0"""
    out = []
    for a2, a3 in poses_deg:
        q = np.zeros(6)
        q[1] = np.radians(a2)
        q[2] = np.radians(a3)
        out.append(q)
    return out


class Tuner(Node):
    def __init__(self):
        super().__init__("gravity_tune")
        self.q = None
        self.dq = None
        self.tau = None
        self.last_stamp = None
        self.create_subscription(JointState, "/joint_states", self._cb, 50)
        self.pub = self.create_publisher(Float64MultiArray, CMD_TOPIC, 10)

    # ── 状态 ────────────────────────────────────────────────────────────────
    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in JOINTS):
            return
        self.q = np.array([msg.position[idx[j]] for j in JOINTS])
        self.dq = (np.array([msg.velocity[idx[j]] for j in JOINTS])
                   if len(msg.velocity) == len(msg.name) else np.zeros(6))
        self.tau = (np.array([msg.effort[idx[j]] for j in JOINTS])
                    if len(msg.effort) == len(msg.name) else np.zeros(6))
        self.last_stamp = time.monotonic()

    def wait_state(self, timeout=20.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.q is not None and (time.monotonic() - self.last_stamp) < 0.3:
                return True
        return False

    # ── 运动 ────────────────────────────────────────────────────────────────
    def move_to(self, goal, duration=4.0):
        """墙钟 + 五次多项式缓动；同时监控实际位置，偏太多就抛异常。"""
        rclpy.spin_once(self, timeout_sec=0.05)
        q0 = self.q.copy()
        rate = 100.0
        period = 1.0 / rate
        t0 = time.monotonic()
        k = 0
        while True:
            a = min(1.0, (time.monotonic() - t0) / max(duration, 1e-3))
            s = 10 * a**3 - 15 * a**4 + 6 * a**5
            cmd = q0 + (goal - q0) * s
            m = Float64MultiArray()
            m.data = [float(x) for x in cmd]
            self.pub.publish(m)
            k += 1
            if a >= 1.0:
                break
            tn = t0 + k * period
            rem = tn - time.monotonic()
            rclpy.spin_once(self, timeout_sec=max(1e-3, min(rem, period)) if rem > 0 else 1e-3)
            # 跟随误差过大 -> 可能是被挡住/补偿严重不足
            if self.q is not None:
                dev = float(np.max(np.abs(self.q - cmd)))
                if dev > 0.35:      # ~20°
                    raise RuntimeError(
                        f"跟随误差过大 ({np.degrees(dev):.1f}°)，中止 —— "
                        "可能是撞到了东西，或者重力补偿严重不足")
        return True

    def settle(self, vel_tol=0.03, need=8, timeout=5.0):
        t0 = time.monotonic()
        ok = 0
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.dq is None:
                continue
            if np.max(np.abs(self.dq)) < vel_tol:
                ok += 1
                if ok >= need:
                    t1 = time.monotonic()
                    while time.monotonic() - t1 < 0.25:
                        rclpy.spin_once(self, timeout_sec=0.02)
                    return True
            else:
                ok = 0
        return False

    # ── 采样 ────────────────────────────────────────────────────────────────
    def sample_pose(self, q_center, amp, reps, duration, verbose=True):
        """在一个位形附近做**成对双向**抖动采样。

        返回 list[dict(q, tau, settled)]，每个样本用**自己的 q** 算 g(q)
        （g 是非线性的，mean(g(q)) ≠ g(mean(q))，所以不能先平均 q）。
        """
        out = []
        for r in range(reps):
            for sgn in (+1.0, -1.0):
                q_cmd = q_center.copy()
                q_cmd[1] += sgn * amp
                q_cmd[2] -= sgn * amp * 1.5
                self.move_to(q_cmd, duration)
                if not self.settle():
                    if verbose:
                        print("        ⚠️ 没静止，丢弃这个样本")
                    continue
                taus = []
                for _ in range(6):
                    rclpy.spin_once(self, timeout_sec=0.05)
                    if self.tau is not None:
                        taus.append(self.tau.copy())
                out.append({"q": self.q.copy(), "tau": np.mean(taus, axis=0),
                            "settled": True})
        return out


# ─────────────────────────────────────────────────────────────────────────────
# 拟合： τ = scale·g(q) + trim      （scale 标量，trim 6 维常数）
# ─────────────────────────────────────────────────────────────────────────────
def build_system(samples, gfn):
    """把 (q_k, τ_k) 叠成线性方程组 A·x = b，x = [scale, trim0..trim5]。

    每个样本贡献 6 行：
       行 j:  [ g_k[j],  e_j ] · [scale; trim] = τ_k[j]
    """
    rows, rhs = [], []
    for s in samples:
        g = gfn(s["q"])
        for j in range(6):
            row = np.zeros(7)
            row[0] = g[j]
            row[1 + j] = 1.0
            rows.append(row)
            rhs.append(s["tau"][j])
    return np.asarray(rows), np.asarray(rhs)


def fit(samples, gfn):
    A, b = build_system(samples, gfn)
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    scale = float(x[0])
    trim = x[1:].copy()
    res = b - A @ x
    return scale, trim, float(np.sqrt((res**2).mean()))


def residual_of(samples, gfn, scale, trim):
    A, b = build_system(samples, gfn)
    x = np.concatenate([[scale], trim])
    res = b - A @ x
    per_axis = [float(np.sqrt((res[j::6] ** 2).mean())) for j in range(6)]
    return float(np.sqrt((res**2).mean())), per_axis


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=os.environ.get("HW_ARM_URDF"))
    ap.add_argument("--poses", default="dopt",
                    help="位形集名（dopt / safe），或自定义 \"q2,q3  q2,q3 ...\"（度）")
    ap.add_argument("--amp", type=float, default=0.010, help="抖动幅度 rad（默认 0.010≈0.57°）")
    ap.add_argument("--reps", type=int, default=3, help="每组抖几个来回（默认 3）")
    ap.add_argument("--max-speed", type=float, default=12.0,
                    help="每段的**峰值**关节速度上限 °/s（默认 12，很慢）。"
                         "实际时长 = max(--move-time, 1.875·Δq/--max-speed)")
    ap.add_argument("--move-time", type=float, default=4.0,
                    help="每段运动的最短时长 s（默认 4）")
    ap.add_argument("--holdout", type=int, default=2,
                    help="留几个位形做交叉验证（默认 2；0=不留）")
    ap.add_argument("--start-pose", default="",
                    help="起始位形 \"q2,q3\"（度）。留空=先回零位再开始")
    ap.add_argument("--return-home", action="store_true", default=True)
    ap.add_argument("--no-return-home", dest="return_home", action="store_false")
    ap.add_argument("--dry-run", action="store_true", help="只打印位形，不动机械臂")
    ap.add_argument("--out", default="", help="把拟合结果写成 yaml")
    ap.add_argument("--yes", action="store_true",
                    help="跳过「继续？」确认提示（用于脚本化）")
    args = ap.parse_args()

    if not args.urdf or not os.path.isfile(args.urdf):
        print(f"❌ URDF 不存在: {args.urdf}")
        return 2

    # ── 位形 ────────────────────────────────────────────────────────────────
    if args.poses in POSE_SETS:
        poses_deg = POSE_SETS[args.poses]
        pname = args.poses
    else:
        try:
            poses_deg = [tuple(float(v) for v in tok.split(","))
                         for tok in args.poses.replace(";", " ").split()]
            pname = "custom"
        except Exception:
            print(f"❌ 解析不了 --poses: {args.poses}")
            return 2
    QS = poses_deg_to_q(poses_deg)

    # ── 安全和限位检查（不动机械臂就能做）──────────────────────────────────
    import yaml as _yaml
    _here = os.path.dirname(os.path.abspath(__file__))
    _jlim = os.path.join(_here, "..", "config", "joint", "joint_limits.yaml")
    if os.path.isfile(_jlim):
        lim = _yaml.safe_load(open(_jlim, encoding="utf-8"))
        LO = np.array([lim[f"joint{j}"]["limit"]["lower"] for j in range(1, 7)])
        HI = np.array([lim[f"joint{j}"]["limit"]["upper"] for j in range(1, 7)])
        bad = [i for i, q in enumerate(QS)
               if np.any(q < LO + np.radians(2)) or np.any(q > HI - np.radians(2))]
        if bad:
            print(f"❌ 位形 {bad} 超出关节限位（留 2° 余量）")
            for i in bad:
                print("   位形 %d: %s" % (i + 1, np.degrees(QS[i]).round(1)))
            return 2
        print("  ✅ 所有位形都在关节限位内（留 2° 余量）")

    # ── 力矩余量检查（用 URDF 里的 tau_limit）─────────────────────────────
    import re as _re
    _urdf_txt = open(args.urdf, encoding="utf-8").read()
    _mt = _re.search(r'name="tau_limit">([^<]+)<', _urdf_txt)
    TAU_LIMIT = (np.array([float(v) for v in _mt.group(1).split()]) if _mt
                 else np.array([40.0, 10.0, 12.0, 3.5, 3.0, 3.0]))
    print(f"  tau_limit = {TAU_LIMIT}")

    # ── 重力模型 ────────────────────────────────────────────────────────────
    import pinocchio as pin
    model = pin.buildModelFromUrdf(args.urdf)
    data = model.createData()

    def gfn(q):
        return np.asarray(pin.rnea(model, data, np.asarray(q, float),
                                   np.zeros(model.nv), np.zeros(model.nv))).copy()

    print(f"  重力模型: URDF 标称（m_total={pin.computeTotalMass(model):.4f} kg）")
    print()
    print(f"  ⭐ 位形集 [{pname}]，共 {len(QS)} 个：")
    print(f"  {'#':<3}{'q2':>8}{'q3':>8}{'g(q) [N·m]':>34}")
    for i, q in enumerate(QS, 1):
        g = gfn(q)
        print(f"  {i:<3}{poses_deg[i-1][0]:>8.0f}{poses_deg[i-1][1]:>8.0f}   "
              + " ".join(f"{v:+.2f}" for v in g))

    # ── 前馈会不会被 tau_limit 削掉 ────────────────────────────────────────
    worst = 0.0
    worst_at = None
    for i, q in enumerate(QS, 1):
        frac = float(np.max(SCALE_MAX * np.abs(gfn(q)) / TAU_LIMIT))
        if frac > worst:
            worst, worst_at = frac, i
    print()
    print(f"  前馈余量: 最坏位形 #{worst_at}，scale 顶到 {SCALE_MAX} 时占用 "
          f"tau_limit 的 **{worst*100:.0f}%**")
    if worst > 0.9:
        print("  ⚠️⚠️ 会撞到 tau_limit 被削顶 —— 削掉之后 effort 就不等于重力需求了，")
        print("       拟合会歪。请换更保守的位形（比如 --poses safe）。")
        if not args.yes:
            try:
                if input("     仍要继续？输入 yes：").strip().lower() != "yes":
                    return 2
            except EOFError:
                return 2
    elif worst > 0.7:
        print("  ⚠️ 余量偏紧（>70%），建议留意 effort 有没有被削")
    else:
        print("  ✅ 余量充足")

    if args.dry_run:
        print()
        print("  （--dry-run：不动机械臂）")
        return 0

    # ── 确认 ────────────────────────────────────────────────────────────────
    if not args.yes:
        print()
        print("  ⚠️ 接下来会**真的动机械臂**，要依次走到上面这些位形。")
        print("     前提：臂已使能、重力补偿已开、手放在急停旁。")
        try:
            ans = input("     继续？输入 yes 回车：").strip().lower()
        except EOFError:
            ans = ""
        if ans != "yes":
            print("  已取消")
            return 1

    # ── 跑 ──────────────────────────────────────────────────────────────────
    rclpy.init()
    node = Tuner()
    try:
        if not node.wait_state():
            print("❌ 收不到 /joint_states —— 机械臂驱动起来了吗？")
            return 3
        print()
        print(f"  当前位置 q = {np.degrees(node.q).round(1)}°")
        print()
        print("  ⚠️ 从当前位置出发，一段一段走。全程监控跟随误差。")
        print()

        all_samples = []
        try:
            for i, q_goal in enumerate(QS, 1):
                dq = q_goal - node.q
                dur = move_duration(dq, args.move_time, args.max_speed)
                peak = 1.875 * np.degrees(np.abs(dq)) / dur
                print(f"  [{i}/{len(QS)}] -> q2={poses_deg[i-1][0]:.0f}° "
                      f"q3={poses_deg[i-1][1]:.0f}°   "
                      f"Δ={np.degrees(dq[1]):+.0f}/{np.degrees(dq[2]):+.0f}°  "
                      f"用时 {dur:.1f}s  峰值 {peak[1]:.0f}/{peak[2]:.0f}°/s", flush=True)
                node.move_to(q_goal, dur)
                if not node.settle():
                    print("        ⚠️ 5 秒内没静止，跳过这个位形")
                    continue
                q_act = node.q.copy()
                dev = np.degrees(q_act - q_goal)
                if np.max(np.abs(dev[1:3])) > 8.0:
                    print(f"        ⚠️ 实际位置和命令差太多（q2/q3 差 "
                          f"{dev[1]:+.1f}/{dev[2]:+.1f}°），跳过")
                    continue
                smp = node.sample_pose(q_goal, args.amp, args.reps, 1.5)
                if not smp:
                    print("        ⚠️ 没采到有效样本")
                    continue
                tau_mean = np.mean([s["tau"] for s in smp], axis=0)
                print("        采到 %d 个样本  τ=[%s] N·m"
                      % (len(smp), ", ".join(f"{v:+.2f}" for v in tau_mean)))
                for s in smp:
                    s["pose_idx"] = i - 1
                all_samples += smp
        except RuntimeError as e:
            print(f"\n  ❌ 中止：{e}")
            if args.return_home:
                print("     正在回零…")
                try:
                    node.move_to(np.zeros(6), 3.0)
                except Exception:      # noqa: BLE001
                    pass
            return 4
        except KeyboardInterrupt:
            print("\n  中断。")
            return 130

        if args.return_home:
            print()
            print("  回到零位…")
            try:
                node.move_to(np.zeros(6), 4.0)
            except Exception:      # noqa: BLE001
                pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if len(all_samples) < 6:
        print(f"❌ 有效样本只有 {len(all_samples)} 个，太少，无法可靠拟合")
        return 5

    # ── 拟合 ────────────────────────────────────────────────────────────────
    used_poses = sorted({s["pose_idx"] for s in all_samples})
    print()
    print("=" * 74)
    print(f"  拟合  （{len(all_samples)} 个样本，{len(used_poses)} 个位形）")
    print("=" * 74)

    base_rms, base_axis = residual_of(all_samples, gfn, 1.0, np.zeros(6))
    print(f"\n  拟合前 (gravity_scale=1.0, trim=0)：  RMS = {base_rms:.4f} N·m")
    print("    " + "  ".join(f"j{j+1}={v:.3f}" for j, v in enumerate(base_axis)))

    scale, trim, fit_rms = fit(all_samples, gfn)
    new_rms, new_axis = residual_of(all_samples, gfn, scale, trim)
    print(f"\n  拟合后：  RMS = {new_rms:.4f} N·m    "
          f"（比拟合前改善 {100*(1-new_rms/base_rms):.0f}%）")
    print("    " + "  ".join(f"j{j+1}={v:.3f}" for j, v in enumerate(new_axis)))

    # ── 交叉验证 ────────────────────────────────────────────────────────────
    if args.holdout > 0 and len(used_poses) > args.holdout + 2:
        rng = np.random.default_rng(0)
        idx = rng.permutation(used_poses)
        hold = set(idx[:args.holdout])
        tr = [s for s in all_samples if s["pose_idx"] not in hold]
        te = [s for s in all_samples if s["pose_idx"] in hold]
        s2, t2, _ = fit(tr, gfn)
        ctrl_rms, _ = residual_of(tr, gfn, s2, t2)
        val_rms, _ = residual_of(te, gfn, s2, t2)
        print()
        print(f"  交叉验证（留出 {args.holdout} 个位形）：")
        print(f"    训练集 RMS {ctrl_rms:.4f}   留出集 RMS **{val_rms:.4f}** N·m")
        if val_rms > ctrl_rms * 2.0:
            print("    ⚠️ 留出集明显更差 —— 6 个位形可能不够，建议加位形或检查是否撞限位")
        else:
            print("    ✅ 留出集和训练集接近，说明这组参数是真收敛，不是过拟合")

    # ── 结果 ────────────────────────────────────────────────────────────────
    scale_clamped = float(np.clip(scale, 0.0, SCALE_MAX))
    print()
    print("=" * 74)
    print("  ⭐ 可以直接粘进 launch 的参数")
    print("=" * 74)
    if abs(scale_clamped - scale) > 1e-6:
        print(f"  ⚠️ 拟合出的 scale={scale:.3f} 超出硬件范围 [0, {SCALE_MAX}]，已截断到 {scale_clamped:.2f}")
    print()
    print(f"    gravity_scale:={scale_clamped:.2f} \\")
    print(f"    gravity_trim:=\""
          + " ".join(f"{v:+.3f}" for v in trim) + "\"")
    print()
    print("  完整命令：")
    print()
    print(f"    ros2 launch hw_arm_bringup hw_arm.launch.py \\")
    print(f"        gravity_scale:={scale_clamped:.2f} \\")
    print(f"        gravity_trim:=\""
          + " ".join(f"{v:+.3f}" for v in trim) + "\"")
    print()

    if scale > SCALE_MAX + 1e-6:
        print("  ⚠️ scale 顶到上限说明**URDF 的重力矩系统性偏小**（可能质心距离偏小）。")
        print("     只靠 scale 补不干净，残余用 trim 兜；长期看要考虑修正 URDF 的质心。")

    # ── 写文件 ──────────────────────────────────────────────────────────────
    if args.out:
        import yaml as _y
        payload = {
            "source": "gravity_tune.py 实测拟合",
            "urdf": args.urdf,
            "pose_set": pname,
            "poses_deg": [list(p) for p in poses_deg],
            "n_samples": len(all_samples),
            "gravity_scale": scale_clamped,
            "gravity_trim": [float(v) for v in trim],
            "rms_before": base_rms,
            "rms_after": new_rms,
            "rms_per_axis_after": new_axis,
        }
        with open(args.out, "w", encoding="utf-8") as f:
            _y.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        print(f"  ✅ 已写入 {args.out}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
