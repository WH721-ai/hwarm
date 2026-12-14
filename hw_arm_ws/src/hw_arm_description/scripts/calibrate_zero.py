#!/usr/bin/env python3
"""六个关节的**电机零点**标定（真机手动版）

═══════════════════════════════════════════════════════════════════════════
为什么会有这个脚本
═══════════════════════════════════════════════════════════════════════════
`calibrate_gripper.py --set-zero` 只处理夹爪（一台电机，固定 0x07）。
六轴臂没有对应工具 —— 换电机、换装配、动过联轴器之后，
电机固件里的绝对零位就和 URDF 的 q=0 对不上了，必须重新置零。

═══════════════════════════════════════════════════════════════════════════
⚠️⚠️ 三个前提，缺一个都不要跑
═══════════════════════════════════════════════════════════════════════════
  1. **电机必须 DISABLED（零力矩）**
     本脚本从头到尾**只发 0xFE（置零）和 0x7FF+0xCC（查询）**，
     一个使能帧（0xFC）、一个 MIT 帧都不会发。
     ⚠️ 但你必须在跑之前自己确认电机已是 disabled 状态
        （没起 bringup，或者起了但 hardware 没 activate）。

  2. **机械臂必须被托住 / 在"自身结构托住"的位形**
     docs/C05_ZERO_G_TEACHING.md 0b 节：
       "q=0（所有关节 0°）时 joint2 / joint3 由机械臂自身结构托住"
     置零后这一点必须仍然成立，否则**一使能就会掉**。

  3. **你要知道"正确零位"的物理位置**
     本脚本无法替你判断"现在这个姿态对不对" ——
     它只负责"把当前角度写成 0"。
     ⚠️ 姿态不对，置零就是把错误固化进固件。

═══════════════════════════════════════════════════════════════════════════
做什么
═══════════════════════════════════════════════════════════════════════════
  ① 读出 6 个关节当前的角度（**电机坐标系**和 **URDF 坐标系**都给）
  ② 逐个（或一次性）确认 → 发 0xFE 把它置零
  ③ 立刻回读，验证确实变成 ≈0
  ④ 把"置零前读到多少"记进 yaml —— 这就是本次修掉的偏移量

  ⚠️ 注意 direction：joint2 / joint3 的 direction = −1，
     所以它们的**电机角度**和 **URDF 角度**符号相反。脚本两个都打印。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
  source /opt/ros/jazzy/setup.bash

  # 1) 先只看不动（强烈建议先跑这个）
  python3 scripts/calibrate_zero.py --dry-run

  # 2) 确认姿态没问题后，逐个置零
  python3 scripts/calibrate_zero.py

  # 3) 只处理某几个关节
  python3 scripts/calibrate_zero.py --joints 2,3

  # 4) 全部一次确认（快，但少了逐个复查的机会）
  python3 scripts/calibrate_zero.py --all --yes

═══════════════════════════════════════════════════════════════════════════
置零之后必须接着做
═══════════════════════════════════════════════════════════════════════════
  1. python3 scripts/calibrate_limits.py --write     # 限位会变
  2. 重新辨识重力参数（零位变了，θ 的 offset 也会变）
       python3 tools/diagnostics/collect_static_gravity.py ...
       gravity_id_cli ...
  3. python3 tools/diagnostics/precision_test.py --all          # 然后才测精度
"""

from __future__ import annotations

import argparse
import datetime as _dt
import math
import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

RAD2DEG = 180.0 / math.pi

# ─────────────────────────────────────────────────────────────────────────────
# 六轴的 CAN / 型号 / 转向 —— 与 hw_arm_hardware.hpp 的 MOTOR_TYPES
# 和 hw_arm_controllers.yaml 的 joint_can_ids 保持一致。
#
# ⚠️⚠️ 注意 joint5 / joint6 的 CAN ID 是**交叉**的：
#         joint_can_ids = "1 2 3 4 6 5"
#         → joint5 用 CAN 0x06，joint6 用 CAN 0x05
#     这不是笔误。改线之后要同步改这里和 yaml，否则会**置零到错误的电机**上。
# ⚠️ 型号与方向也**必须**和 xacro 里的 direction 一致，
#    否则你置的是另一台电机的零。
ARM = [
    # (joint_no, can_id, motor_type, direction)
    #
    # ⚠️ 这里**必须**和实际生效的硬件配置一致。
    #    2026-11-15 那次是用 change_id 把电机**固件 ID 真正交换过**的
    #    （经临时 ID 7 中转），所以现在 joint5 的电机固化 ID 就是 0x05，
    #    joint6 是 0x06，`joint_can_ids` 参数保持默认（被注释掉）。
    #
    # ⚠️⚠️ 2026-12-06 修正：以前这里写的是 5->0x06 / 6->0x05（交叉），
    #    是照着 xacro 里**被注释掉**的那行抄的。实际硬件走默认映射，
    #    所以两个读数一直是对调的 —— dry-run 里报"joint5 偏 54.96°"
    #    其实是 joint6。--all 全置零不受影响（6 台都置），但单关节操作会置错电机。
    (1, 0x01, "10010L", +1),
    (2, 0x02, "6216P",  -1),
    (3, 0x03, "4340",   -1),
    (4, 0x04, "4310P",  +1),
    (5, 0x05, "4310",   +1),     # ← CAN 0x05（默认映射）
    (6, 0x06, "4310",   +1),     # ← CAN 0x06（默认映射）
]

DEFAULT_OUT = os.path.join(os.path.dirname(_HERE),
                           "config", "zero_calibration.yaml")


# ─────────────────────────────────────────────────────────────────────────────
def read_angles(buses, specs, n_poll=15, timeout=0.05):
    """读一批关节的角度。

    返回 {joint_no: dict(q=..., err=..., seen=...)}
    q 是**电机坐标系**；URDF 坐标 = q * direction。
    """
    for b in buses.values():
        b.query()
    t0 = time.time()
    while time.time() - t0 < n_poll * timeout:
        for b in buses.values():
            b.poll(timeout)
        if all(b.state.get(mid, {}).get("seen")
               for b in buses.values() for mid in b.ids):
            break
    out = {}
    for jn, can_id, mtype, d in specs:
        st = buses[mtype].state.get(can_id, {})
        out[jn] = dict(q=st.get("q", float("nan")),
                       err=st.get("err", 0),
                       seen=bool(st.get("seen")))
    return out


def open_buses(can, fd, specs):
    """按电机型号分组建 Bus（Bus 的 poll 解码依赖 pMax，所以型号必须对）。"""
    from dm_probe import Bus, LIMITS
    groups: dict[str, list[int]] = {}
    for _, can_id, mtype, _ in specs:
        if mtype not in LIMITS:
            print(f"❌ 型号 {mtype!r} 不在 dm_probe.LIMITS 里，可选：{list(LIMITS)}")
            sys.exit(2)
        groups.setdefault(mtype, []).append(can_id)
    buses = {m: Bus(can, m, ids, fd=fd) for m, ids in groups.items()}
    for m, b in buses.items():
        print(f"  Bus[{m}] ids={[hex(i) for i in b.ids]}  "
              f"pMax/vMax/tMax={LIMITS[m]}")
    return buses


def write_yaml(path, payload):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    lines = [f"# 六轴电机零点标定记录",
             f"# 生成时间: {payload['stamp']}",
             f"# CAN 接口: {payload['can']}",
             "#",
             "# q_before_motor  置零前读到的电机坐标系角度（rad）—— 这就是被抹掉的偏移",
             "# q_before_urdf   = q_before_motor * direction（URDF 坐标系）",
             "",
             "offsets:"]
    for jn, r in payload["joints"].items():
        lines.append(f"  joint{jn}:")
        lines.append(f"    can_id: 0x{r['can_id']:02X}")
        lines.append(f"    motor_type: {r['motor_type']}")
        lines.append(f"    direction: {r['direction']:+d}")
        lines.append(f"    q_before_motor: {r['q_before_motor']:+.6f}")
        lines.append(f"    q_before_urdf: {r['q_before_urdf']:+.6f}")
        lines.append(f"    q_after_motor: {r['q_after_motor']:+.6f}")
    lines.append("")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"\n  ✅ 记录已写入 {path}")


# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", default="can0", help="CAN 接口，默认 can0")
    ap.add_argument("--fd", action="store_true",
                    help="用 CAN-FD（默认经典 CAN，与 calibrate_gripper 一致）")
    ap.add_argument("--joints", default="",
                    help="只处理这些关节，如 2,3（默认全部 1-6）")
    ap.add_argument("--dry-run", action="store_true",
                    help="**只读不写**：打印当前角度和将要抹掉的偏移，不发 0xFE")
    ap.add_argument("--all", action="store_true",
                    help="一次性确认全部关节（而不是逐个确认）")
    ap.add_argument("--yes", action="store_true", help="跳过所有确认（危险）")
    ap.add_argument("--output", default=DEFAULT_OUT, help="记录 yaml 路径")
    args = ap.parse_args()

    # 选关节
    want = set(range(1, 7))
    if args.joints:
        try:
            want = {int(x) for x in args.joints.split(",") if x.strip()}
        except ValueError:
            print(f"❌ --joints 格式错：{args.joints!r}（要像 2,3）")
            return 2
        if not want or not want <= set(range(1, 7)):
            print(f"❌ --joints 只能是 1..6 的子集，收到 {sorted(want)}")
            return 2
    specs = [s for s in ARM if s[0] in want]

    print("═" * 74)
    print(" 六轴电机零点标定")
    print("═" * 74)
    print(" ⚠️ 前提 1：电机必须 **DISABLED**（零力矩）。本脚本只发置零帧和查询帧。")
    print(" ⚠️ 前提 2：机械臂在「自身结构托住」的位形（q=0 就是那个位形）。")
    print(" ⚠️ 前提 3：你确认现在这个物理姿态**就是要当作零位的姿态**。")
    print()
    print(" ⚠️ 置零后：旧限位、旧重力参数全部作废，必须重做。")

    if not args.dry_run and not args.yes:
        print("\n 确认以上三条都满足：")
        try:
            if input("   输入 yes 回车继续：").strip().lower() != "yes":
                print("   已取消")
                return 0
        except (EOFError, KeyboardInterrupt):
            print("\n   已取消")
            return 0

    print("\n连接 CAN ...")
    buses = open_buses(args.can, args.fd, specs)

    # ① 读当前角度
    print("\n读当前角度 ...")
    cur = read_angles(buses, specs)
    missing = [jn for jn, r in cur.items() if not r["seen"]]
    if missing:
        print(f"  ❌ 收不到这些关节的状态帧：{missing}")
        print("     查：can0 是否 UP（ip link show can0）；电机是否上电；"
              "ID 是否对（python3 scan_motors.py）")
        return 1

    print(f"\n  {'关节':<9}{'CAN':>6}{'型号':>9}{'dir':>5}"
          f"{'电机 q':>12}{'URDF q':>12}{'err':>8}")
    for jn, can_id, mtype, d in specs:
        r = cur[jn]
        print(f"  joint{jn:<4} 0x{can_id:02X}{mtype:>9}{d:>+5d}"
              f"{r['q']:>+11.5f}{r['q']*d:>+11.5f}  0x{r['err']:X}")

    print("\n  ⚠️ 上面 URDF q 就是**当前要抹掉的偏移**。理想零位时应该全是 0。")
    worst = max(abs(cur[jn]["q"] * d) for jn, _, _, d in specs) * RAD2DEG
    print(f"     最大偏离 {worst:.2f}°")
    if worst > 30.0:
        print("     ⚠️⚠️ 偏离 >30°，姿态很可能**不是**零位姿态。先别置零，"
              "把机械臂摆到正确位置再重跑。")

    # 有错误码的电机不要动
    bad = [jn for jn, r in cur.items() if r["err"] >= 0x8]
    if bad:
        print(f"\n  ❌ 这些关节有故障码（err>=0x8），拒绝置零：{bad}")
        for jn in bad:
            print(f"       joint{jn}: err=0x{cur[jn]['err']:X}")
        print("     → 先排故，再标定零点。")
        return 1

    if args.dry_run:
        print("\n  （--dry-run：没有发任何写入帧）")
        print("  确认姿态正确后去掉 --dry-run 重跑。")
        return 0

    # ② 逐个确认
    targets = [jn for jn, _, _, _ in specs]
    if not args.all and not args.yes:
        print("\n逐个确认（每个关节回车确认，输 n 跳过）：")
        ok = []
        for jn, can_id, mtype, d in specs:
            r = cur[jn]
            prompt = (f"  joint{jn} (CAN 0x{can_id:02X} {mtype})  "
                      f"当前 URDF q={r['q']*d:+.4f} rad "
                      f"({r['q']*d*RAD2DEG:+.2f}°)，把它置零？[Y/n] ")
            try:
                a = input(prompt).strip().lower()
            except (EOFError, KeyboardInterrupt):
                print("\n  中断")
                return 0
            if a in ("", "y", "yes"):
                ok.append(jn)
        targets = ok
        if not targets:
            print("  没有要置零的关节，退出。")
            return 0

    # ③ 发 0xFE
    print(f"\n置零 {targets} ...")
    for jn, can_id, mtype, d in specs:
        if jn not in targets:
            continue
        b = buses[mtype]
        before = b.state.get(can_id, {}).get("q", float("nan"))
        b.set_zero()                      # 0xFE，只对这台电机
        time.sleep(0.15)
        print(f"  joint{jn} (0x{can_id:02X}) 已发置零帧，置零前 q={before:+.5f} rad")

    # ④ 回读验证
    print("\n回读验证 ...")
    time.sleep(0.3)
    after = read_angles(buses, specs)
    bad_after = []
    for jn, can_id, mtype, d in specs:
        if jn not in targets:
            continue
        qa = after[jn]["q"]
        ok = abs(qa) < math.radians(0.5)
        print(f"  joint{jn}: q = {qa:+.5f} rad = {qa*RAD2DEG:+.3f}°  "
              f"{'✅' if ok else '❌ 没有归零，可能是固件/ID 问题'}")
        if not ok:
            bad_after.append(jn)

    # ⑤ 记录
    stamp = _dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    payload = dict(stamp=stamp, can=args.can, joints={})
    for jn, can_id, mtype, d in specs:
        payload["joints"][jn] = dict(
            can_id=can_id, motor_type=mtype, direction=d,
            q_before_motor=cur[jn]["q"],
            q_before_urdf=cur[jn]["q"] * d,
            q_after_motor=after[jn]["q"])
    write_yaml(args.output, payload)

    print("\n" + "═" * 74)
    if bad_after:
        print(f" ⚠️ 这些关节回读不是 0：{bad_after} —— 别继续往下做")
    else:
        print(" ✅ 全部归零成功")
    print("═" * 74)
    print("\n 接下来**必须**按顺序做（旧数据全部作废）：")
    print("   1. python3 scripts/calibrate_limits.py --write")
    print("        → 限位会变（零位动了，绝对限位跟着动）")
    print("   2. 重新辨识重力参数")
    print("        → collect_static_gravity.py + gravity_id_cli")
    print("        → http 零位变了，θ 里的 offsets 不再对")
    print("   3. python3 tools/diagnostics/precision_test.py --all")
    print("        → 这才测运动学精度")
    return 0


if __name__ == "__main__":
    sys.exit(main())
