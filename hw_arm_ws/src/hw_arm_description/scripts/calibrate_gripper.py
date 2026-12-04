#!/usr/bin/env python3
"""夹爪电机标定：置零 + 行程范围测量（裸 CAN，**不经过 ros2_control**）

为什么不用 ros2_control：
  夹爪关节现在在 URDF 里还是 fixed，ros2_control 拒绝给 fixed 关节挂接口。
  而把它改成 prismatic 会让 URDF 的 nq 由 6 变 7，重力模型（60 个 θ̂ 参数）
  立刻失配并静默退回标称参数。所以标定这一步绕开 ros2_control，直接走 CAN。

  ⚠️ 运行前必须先把 ros2_control / 任何占用 can0 的进程停掉，
     否则两条链路抢同一台电机，行为不可预期。

用法
────
1) 置零（把当前角度记成电机零点）

    # 先确保电机在你要当作"零位"的那个位置（一般是夹爪**完全闭合**）
    python3 calibrate_gripper.py --set-zero

   ⚠️ 置零是**写进电机固件**的操作，会永久改变编码器偏置。
      做完之后原来所有基于旧零位的 URDF/标定都失效，必须重新标范围。

2) 测行程范围（你来手动转电机）

    python3 calibrate_gripper.py --range

   流程：
     · 电机被使能成 kp=0 / 小 kd —— **没有任何保持力**，手能直接转
     · 你把夹爪从一头慢慢转到另一头（到机械限位前停手）
     · 脚本持续采样，记录 min/max
     · 转完按回车，输出结果并写入 yaml

   ⚠️ 用手转的时候慢一点：kp=0 时机械臂那套保护都不适用，
      撞到硬限位只能靠你的手。到位就停，别硬顶。

输出
────
默认写到 src/hw_arm_description/config/gripper_calibration.yaml，
供 gen_frames.py / URDF / 硬件参数读取。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

# ── 复用 dm_probe.py 里已经验证过的裸 CAN 实现（不重复造轮子）
_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

try:
    from dm_probe import Bus, LIMITS          # noqa: E402
except ImportError as e:                       # pragma: no cover
    print(f"❌ 无法 import dm_probe.py（应与本脚本同目录）：{e}")
    sys.exit(2)

RAD2DEG = 180.0 / math.pi

# ⚠️ 曾是 os.path.join(dirname(_SCRIPTS), "..", "config", ...)，
#    结果算成了 <ws>/src/config/ —— 少退了一层。
#    正确是 <ws>/src/hw_arm_description/config/。
_PKG_ROOT = os.path.dirname(_SCRIPTS)          # .../hw_arm_description
DEFAULT_OUT = os.path.join(_PKG_ROOT, "config", "gripper_calibration.yaml")


# ─────────────────────────────────────────────────────────────────────────────
# 输出
# ─────────────────────────────────────────────────────────────────────────────
def write_yaml(path: str, payload: dict) -> None:
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    lines = [
        "# 夹爪电机标定结果 —— 由 calibrate_gripper.py 生成，请勿手改",
        "#",
        "# zero_set_utc : 置零时刻（UTC）。置零之后这个文件才有意义",
        "# q_zero_rad   : 零位。置零成功的话这里恒为 0（电机自己的坐标系）",
        "# q_min_rad    : 从零位往负方向能转到的最远处（实测）",
        "# q_max_rad    : 从零位往正方向能转到的最远处（实测）",
        "",
    ]
    for k, v in payload.items():
        if isinstance(v, str):
            lines.append(f'{k}: "{v}"')
        elif isinstance(v, bool):
            lines.append(f"{k}: {'true' if v else 'false'}")
        else:
            lines.append(f"{k}: {v}")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"\n✅ 已写入 {path}")


# ─────────────────────────────────────────────────────────────────────────────
# 置零
# ─────────────────────────────────────────────────────────────────────────────
def do_set_zero(bus: Bus, mid: int, yes: bool) -> int:
    print(f"\n── 置零（CAN ID 0x{mid:02X}）──")
    print("  ⚠️ 这会把**当前角度**写进电机固件的零点偏置。")
    print("  ⚠️ 做完之后之前所有的零位/限位标定全部作废。")

    # 先读一次当前角度，让用户确认位置对不对
    bus.query()
    for _ in range(12):
        bus.poll(0.05)
        if bus.state.get(mid, {}).get("seen"):
            break
    st = bus.state.get(mid, {})
    if not st.get("seen"):
        print(f"  ❌ 收不到 0x{mid:02X} 的状态帧。")
        print("     查：can0 是否 UP、电机是否上电、ID 是否为 "
              f"0x{mid:02X}（python3 scan_motors.py 可扫）")
        return 1

    q = st["q"]
    err = st["err"]
    print(f"  当前角度 = {q:+.5f} rad = {q * RAD2DEG:+.2f}°   err=0x{err:X}")
    if err >= 0x8:
        print(f"  ❌ 电机报错 0x{err:X}（0x8+ 为故障），先排查再置零")
        return 1

    if not yes:
        ans = input("\n  确认要把**这个角度**设为电机零点吗？输入 yes 继续 > ").strip()
        if ans.lower() != "yes":
            print("  已取消，什么都没做。")
            return 1

    bus.set_zero()
    time.sleep(0.2)
    # 置零后重新读一次，应该接近 0
    bus.query()
    for _ in range(12):
        bus.poll(0.05)
    q_after = bus.state.get(mid, {}).get("q", float("nan"))
    print(f"  置零后角度 = {q_after:+.5f} rad = {q_after * RAD2DEG:+.3f}°")

    ok = abs(q_after) < 0.05      # 允许 0.05 rad 的延迟误差
    write_yaml(DEFAULT_OUT, {
        "valid": ok,
        "zero_set_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "can_id": f"0x{mid:02X}",
        "motor_type": "4310",
        "q_zero_rad": 0.0,
        "q_after_zero_rad": round(q_after, 6),
        "note": ("置零成功" if ok else
                 "置零后读数偏离 0 过多，可能没生效或通信有延迟"),
    })
    if ok:
        print("\n✅ 置零成功。接下来跑 --range 测行程：")
        print("   python3 calibrate_gripper.py --range")
        return 0
    print("\n⚠️ 置零后读数没回到 0，请复查。")
    return 1


# ─────────────────────────────────────────────────────────────────────────────
# 测行程
# ─────────────────────────────────────────────────────────────────────────────
def do_range(bus: Bus, mid: int, kd: float, out_path: str, duration: float) -> int:
    print(f"\n── 行程测量（CAN ID 0x{mid:02X}）──")
    print("  电机将以 kp=0 / kd=%.2f 使能 —— **没有任何保持力**，可以直接用手转。" % kd)
    print("  ⚠️ 慢慢转，快到机械限位就停手。kp=0 时没有任何软限位保护。")

    # 使能（kp=0，只在当前位置给一点点阻尼，避免完全失控）
    bus.enable()
    time.sleep(0.15)
    bus.query()
    for _ in range(10):
        bus.poll(0.05)

    st = bus.state.get(mid, {})
    if not st.get("seen"):
        print(f"  ❌ 使能后仍收不到 0x{mid:02X} 的状态帧")
        return 1
    if st["err"] >= 0x8:
        print(f"  ❌ 电机报错 0x{st['err']:X}，先排查")
        return 1

    q_start = st["q"]
    print(f"  起始角度 = {q_start:+.4f} rad = {q_start * RAD2DEG:+.2f}°")
    print()
    print("  现在请转电机：先转到**一头**的尽头，再转到**另一头**的尽头。")
    print(f"  最多采集 {duration:.0f} 秒。中途按 Ctrl-C 也可以提前结束。")
    print()

    q_min = q_max = q_start
    samples = 0
    t0 = time.time()
    holder = 0.0        # 当前位置当作保持目标（kp=0 时这个值无所谓，填着以防万一）
    try:
        while time.time() - t0 < duration:
            # kp=0，只给 kd 阻尼；位置字段填当前角度（kp=0 时它不起作用）
            bus.mit({mid: (0.0, kd, holder, 0.0, 0.0)})
            bus.poll(0.02)
            st = bus.state.get(mid, {})
            if st.get("seen"):
                q = st["q"]
                if q < q_min:
                    q_min = q
                if q > q_max:
                    q_max = q
                samples += 1
                sys.stdout.write(
                    f"\r  当前 {q:+7.4f} rad ({q * RAD2DEG:+7.2f}°)   "
                    f"min {q_min:+7.4f}  max {q_max:+7.4f}   样本 {samples}")
                sys.stdout.flush()
                if st["err"] >= 0x8:
                    print(f"\n  ❌ 电机报错 0x{st['err']:X}，停止")
                    break
    except KeyboardInterrupt:
        print("\n  （手动中断）")
    finally:
        sys.stdout.write("\n")

    span = q_max - q_min
    print(f"\n  采样 {samples} 点")
    print(f"  最小 {q_min:+.4f} rad = {q_min * RAD2DEG:+8.2f}°")
    print(f"  最大 {q_max:+.4f} rad = {q_max * RAD2DEG:+8.2f}°")
    print(f"  行程 {span:+.4f} rad = {span * RAD2DEG:+8.2f}°")

    if samples < 50:
        print("  ⚠️ 样本太少，结论不可靠（是不是没转？）")
    if span < 0.05:
        print("  ⚠️ 行程几乎为 0 —— 电机没动，或者 kp 没真正降下来")
    if abs(q_max) > 12.0 or abs(q_min) > 12.0:
        print("  ⚠️ 接近编码器量程 ±12.5 rad，检查 ID 是不是选错了")

    write_yaml(out_path, {
        "valid": samples >= 50 and span > 0.05,
        "measured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "can_id": f"0x{mid:02X}",
        "motor_type": "4310",
        "q_zero_rad": 0.0,
        "q_min_rad": round(q_min, 5),
        "q_max_rad": round(q_max, 5),
        "span_rad": round(span, 5),
        "span_deg": round(span * RAD2DEG, 2),
        "samples": samples,
        "note": "行程为实测值；零位由 --set-zero 决定，改零位后要重测",
    })

    print()
    print("  下一步：把 q_min_rad / q_max_rad 填进 URDF 的夹爪关节 limit，")
    print("  并把 gr_joint1 由 fixed 改成 prismatic（同时处理 6→7 自由度的重力模型）。")
    return 0


# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(
        description="夹爪电机标定：置零 / 测行程（裸 CAN，不经过 ros2_control）")
    ap.add_argument("--can", default="can0", help="CAN 接口，默认 can0")
    ap.add_argument("--id", type=lambda s: int(s, 0), default=0x07,
                    help="夹爪电机发送 CAN ID，默认 0x07")
    ap.add_argument("--motor-type", default="4310",
                    choices=["3507", "4310", "4310P", "4340", "6006",
                             "8006", "8009", "10010L", "10010", "3510", "6215"],
                    help="达妙型号（决定 pMax/vMax/tMax 量程），默认 4310")
    ap.add_argument("--fd", action="store_true", help="用 CAN-FD（默认经典 CAN）")
    ap.add_argument("--set-zero", action="store_true",
                    help="把当前角度设为电机零点（写固件，不可撤销）")
    ap.add_argument("--range", action="store_true",
                    help="手动转电机，测量可用行程")
    ap.add_argument("--kd", type=float, default=0.1,
                    help="测行程时给的阻尼（很小，只是为了不失控），默认 0.1")
    ap.add_argument("--duration", type=float, default=120.0,
                    help="测行程最长采集秒数，默认 120")
    ap.add_argument("--output", default=DEFAULT_OUT, help="结果 yaml 路径")
    ap.add_argument("--yes", action="store_true", help="置零时跳过确认（危险）")
    args = ap.parse_args()

    if not (args.set_zero or args.range):
        print("❌ 必须指定 --set-zero 或 --range（或两个都做）")
        print("   典型顺序：")
        print("     1) 把夹爪放到要当作零位的位置")
        print("     2) python3 calibrate_gripper.py --set-zero")
        print("     3) python3 calibrate_gripper.py --range")
        return 2

    if args.motor_type not in LIMITS:
        print(f"❌ 不支持的型号 {args.motor_type}，可选：{list(LIMITS)}")
        return 2

    print(f"CAN 接口 {args.can}   电机 ID 0x{args.id:02X}   型号 {args.motor_type}")
    print(f"量程 pMax/vMax/tMax = {LIMITS[args.motor_type]}")

    bus = Bus(args.can, args.motor_type, [args.id], fd=args.fd)
    rc = 0
    try:
        if args.set_zero:
            rc = do_set_zero(bus, args.id, args.yes)
        if args.range and rc == 0:
            rc = do_range(bus, args.id, args.kd, args.output, args.duration)
    finally:
        try:
            bus.disable()
        except Exception:                       # noqa: BLE001
            pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
