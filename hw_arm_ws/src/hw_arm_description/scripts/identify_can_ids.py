#!/usr/bin/env python3
"""搞清楚「哪个 CAN ID 对应哪个物理关节」—— 只读，不使能

═══════════════════════════════════════════════════════════════════════════
为什么需要
═══════════════════════════════════════════════════════════════════════════
代码里有三处对 joint5 / joint6 的 CAN ID 说法**不一致**：

    hw_arm_hardware.hpp   SEND_CAN_IDS = {0x01..0x06}      -> joint5 = 0x05
    hw_arm.ros2_control.xacro                              -> <param name="joint_can_ids">
                                                              被**注释掉**了，所以硬件用默认
    calibrate_zero.py     (5, 0x06, ...) (6, 0x05, ...)     -> joint5 = 0x06   ❌
    sync_real_to_mujoco.py 同上                             -> joint5 = 0x06   ❌

所以「joint5 到底在 0x05 还是 0x06」必须**用物理动作确认**，不能靠读代码。

═══════════════════════════════════════════════════════════════════════════
怎么用
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh
    python3 identify_can_ids.py

它会按 CAN ID 顺序（0x01..0x06）实时打印 6 个电机的角度，**不按关节名**。

然后你**只用手转动一个关节**（比如 joint5 的电机），看哪一列在变：

    CAN 0x01  CAN 0x02  CAN 0x03  CAN 0x04  CAN 0x05  CAN 0x06
     -0.01     +0.01     +0.01     -0.01     -0.01     -0.01
     -0.01     +0.01     +0.01     -0.01     -0.01    +12.34   <-- 变的这个
                                                        ^^^^^^
     => joint5 在 CAN 0x06，代码里的交叉映射是**对的**

一次转一个关节，把 6 个都对一遍，就能确定真实映射。

═══════════════════════════════════════════════════════════════════════════
安全
═══════════════════════════════════════════════════════════════════════════
只发 `0x7FF + [id_lo, id_hi, 0xCC, 0x00]` 查询帧。
**不发 0xFC / 0xFD / MIT / 0xFE** —— 电机全程 DISABLED、零力矩。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

# CAN id -> 型号（型号只影响反馈帧解码的量程）
CAN_SPECS = [
    (0x01, "10010L"),
    (0x02, "6216P"),
    (0x03, "4340"),
    (0x04, "4310P"),
    (0x05, "4310"),
    (0x06, "4310"),
]


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", default="can0")
    ap.add_argument("--fd", action="store_true")
    ap.add_argument("--rate", type=float, default=5.0, help="打印频率 Hz")
    ap.add_argument("--range", type=float, default=60.0,
                    help="只有角速度超过这个值(deg/s)才高亮，默认 60")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    from dm_probe import Bus

    groups = {}
    for cid, mt in CAN_SPECS:
        groups.setdefault(mt, []).append(cid)
    buses = {}
    for mt, ids in groups.items():
        buses[mt] = Bus(args.can, mt, ids, fd=args.fd)

    print("  只发 0x7FF+0xCC 查询帧；不发使能/失能/MIT/置零帧")
    print("  ⭐ 用手只转**一个**关节，看哪一列在变\n")

    header = "  " + "".join(f"{f'0x{cid:02X}':>12}" for cid, _ in CAN_SPECS)
    print(header)
    prev = None
    t_prev = None
    try:
        while True:
            for b in buses.values():
                b.query()
            t0 = time.time()
            while time.time() - t0 < 0.08:
                for b in buses.values():
                    b.poll(0.005)
            now = time.time()
            cur = []
            for cid, mt in CAN_SPECS:
                st = buses[mt].state.get(cid, {})
                cur.append(st.get("q") if st.get("seen") else None)
            if prev is not None and t_prev is not None:
                dt = max(now - t_prev, 1e-6)
                line = "  "
                for i, q in enumerate(cur):
                    if q is None:
                        line += f"{'--':>12}"
                        continue
                    spd = (abs(q - prev[i]) / dt * 180.0 / math.pi
                           if prev[i] is not None else 0.0)
                    s = f"{math.degrees(q):>+11.2f}"
                    line += s + ("*" if spd > args.range else " ")
                print(line)
            prev = cur
            t_prev = now
            time.sleep(1.0 / max(args.rate, 1.0))
    except KeyboardInterrupt:
        print("\n  Ctrl-C 退出。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
