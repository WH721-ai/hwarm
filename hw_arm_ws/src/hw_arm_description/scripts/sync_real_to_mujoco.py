#!/usr/bin/env python3
"""把真机的实时关节角映射到 MuJoCo —— **真机摆成什么姿态，仿真就显示什么姿态**

═══════════════════════════════════════════════════════════════════════════
为什么需要
═══════════════════════════════════════════════════════════════════════════
真机零位重标定之后，仿真和真机的零位是同一个物理姿态，所以

        真机编码器读数  ==  仿真 qpos

可以直接把真机读数灌进 MuJoCo，肉眼看两边对不对得上。

═══════════════════════════════════════════════════════════════════════════
⭐ 安全：只读，绝不使能
═══════════════════════════════════════════════════════════════════════════
本脚本只发 `0x7FF + [id_lo, id_hi, 0xCC, 0x00]` 查询帧，让电机回一帧状态。
- **不发 0xFC（使能）**
- **不发 0xFD（失能）**
- **不发任何 MIT 控制帧**
- **不发 0xFE（置零）**

所以电机全程保持 DISABLED、零力矩。你用手推机械臂，它能读出来，
但**绝不会有任何力矩**。同时 MuJoCo 那边只用 `mj_forward`，不跑 `mj_step`，
所以仿真里的臂也不会因为重力掉下来。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    source ~/hw_arm/hw_arm_ws/src/hw_arm_description/scripts/env.sh

    # 打开 MuJoCo 窗口，实时跟随真机
    python3 sync_real_to_mujoco.py

    # 不开窗口，只在终端打印（对拍用）
    python3 sync_real_to_mujoco.py --headless

    # 如果两边零位还差一个固定量，用 --offset-deg 补
    python3 sync_real_to_mujoco.py --offset-deg "0 0 0 0 0 0"

    # 打印每帧的偏差统计（真机 vs 仿真里上一次的值）
    python3 sync_real_to_mujoco.py --verbose

⚠️ 需要显示环境（MuJoCo viewer）。没有 DISPLAY 时用 --headless。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np

# 关节 -> (CAN id, 型号, direction)
# ⚠️ 2026-11-15 用 change_id 把 joint5/joint6 的电机**固件 ID 真正交换过**，
#    所以 xacro 里 `joint_can_ids` 保持默认（被注释掉），实际是 joint5=0x05。
#    2026-12-06 修正：以前这里照抄注释写成了交叉映射，导致 q5/q6 读数对调。
SPECS = [
    (1, 0x01, "10010L", +1),
    (2, 0x02, "6216P",  -1),
    (3, 0x03, "4340",   -1),
    (4, 0x04, "4310P",  +1),
    (5, 0x05, "4310",   +1),     # ⚠️ 默认映射：joint5 = 0x05
    (6, 0x06, "4310",   +1),     # ⚠️ 默认映射：joint6 = 0x06
]
JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]


def _scripts_dir() -> str:
    return os.path.dirname(os.path.abspath(__file__))


def default_scene() -> str:
    here = _scripts_dir()
    cand = [
        os.path.join(here, "..", "..", "hw_arm_mujoco", "mjcf", "scene_hold.xml"),
        os.path.join(here, "..", "..", "hw_arm_mujoco", "mjcf", "scene.xml"),
    ]
    for c in cand:
        c = os.path.abspath(c)
        if os.path.isfile(c):
            return c
    return os.path.abspath(cand[0])


class RealReader:
    """只读的真机角度读取器（0x7FF + 0xCC）。"""

    def __init__(self, iface: str, fd: bool):
        sys.path.insert(0, _scripts_dir())
        from dm_probe import Bus, LIMITS  # noqa: F401

        groups = {}
        for _, cid, mt, _ in SPECS:
            groups.setdefault(mt, []).append(cid)
        self.buses = {}
        for mt, ids in groups.items():
            self.buses[mt] = Bus(iface, mt, ids, fd=fd)
        self.missing = 0

    def read(self) -> np.ndarray:
        """返回 6 个 URDF 坐标的角度（rad）。读不到的是 nan。"""
        for b in self.buses.values():
            b.query()
        t0 = time.time()
        while time.time() - t0 < 0.08:
            for b in self.buses.values():
                b.poll(0.005)
        out = np.full(6, np.nan)
        for i, (_, cid, mt, d) in enumerate(SPECS):
            st = self.buses[mt].state.get(cid, {})
            if st.get("seen"):
                out[i] = st.get("q", float("nan")) * d
        return out


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", default="can0", help="CAN 接口（默认 can0）")
    ap.add_argument("--fd", action="store_true", help="用 CANFD（我们这条是经典 CAN）")
    ap.add_argument("--scene", default="", help="MuJoCo scene.xml 路径")
    ap.add_argument("--offset-deg", default="0 0 0 0 0 0",
                    help="真机 -> 仿真的附加偏移（度），默认全 0")
    ap.add_argument("--headless", action="store_true", help="不开窗口，只打印")
    ap.add_argument("--rate", type=float, default=20.0, help="刷新率 Hz，默认 20")
    ap.add_argument("--verbose", action="store_true", help="每帧打印六个数")
    ap.add_argument("--period", type=float, default=0.5,
                    help="非 verbose 时的打印周期（秒），默认 0.5")
    args = ap.parse_args()

    off = np.radians([float(x) for x in args.offset_deg.split()])
    if len(off) != 6:
        print(f"❌ --offset-deg 要 6 个数，收到 {len(off)}")
        return 2

    import mujoco
    scene = args.scene or default_scene()
    if not os.path.isfile(scene):
        print(f"❌ 找不到 scene: {scene}")
        return 2
    model = mujoco.MjModel.from_xml_path(scene)
    data = mujoco.MjData(model)
    print(f"  MuJoCo: {scene}")
    print(f"  nq={model.nq}  adj={list(model.jnt_type)}")

    rd = RealReader(args.can, args.fd)
    print(f"  CAN: {args.can}  fd={args.fd}")
    print(f"  偏移: {np.round(np.degrees(off), 3)} deg")
    print()
    print("  ⚠️ 只发 0x7FF+0xCC 查询帧 —— 不发使能/失能/MIT/置零帧")
    print("  ⚠️ 电机保持 DISABLED、零力矩；仿真只 mj_forward 不 mj_step")
    print()

    try:
        if args.headless:
            return _headless_loop(rd, model, data, off, args)
        return _viewer_loop(rd, model, data, off, args)
    except KeyboardInterrupt:
        print("\n  Ctrl-C 退出。")
        return 0


def _push(rd, model, data, off, names):
    q = rd.read()
    if np.isnan(q).any():
        bad = [names[i] for i in range(6) if np.isnan(q[i])]
        return None, bad
    data.qpos[:] = q + off
    import mujoco
    mujoco.mj_forward(model, data)
    return q, []


def _headless_loop(rd, model, data, off, args) -> int:
    names = JOINT_NAMES
    t_next = 0.0
    n_bad = 0
    try:
        while True:
            q, bad = _push(rd, model, data, off, names)
            if bad:
                n_bad += 1
                if n_bad % 20 == 1:
                    print(f"  ⚠️ 读不到: {bad}")
            now = time.time()
            if q is not None and now >= t_next:
                t_next = now + args.period
                s = "  ".join(f"{math.degrees(v):+8.2f}" for v in q)
                print(f"  真机 [deg] {s}")
                if args.verbose:
                    s2 = "  ".join(f"{math.degrees(data.qpos[i]):+8.2f}" for i in range(6))
                    print(f"  仿真 [deg] {s2}")
            time.sleep(1.0 / max(args.rate, 1.0))
    except KeyboardInterrupt:
        print("\n  Ctrl-C 退出。")
    return 0


def _viewer_loop(rd, model, data, off, args) -> int:
    import mujoco.viewer
    names = JOINT_NAMES
    n_bad = 0
    with mujoco.viewer.launch_passive(model, data) as viewer:
        print("  窗口已开。关闭窗口或 Ctrl-C 退出。\n")
        while viewer.is_running():
            q, bad = _push(rd, model, data, off, names)
            if bad:
                n_bad += 1
            if q is not None and args.verbose:
                s = "  ".join(f"{math.degrees(v):+8.2f}" for v in q)
                print(f"  真机 [deg] {s}")
            viewer.sync()
            time.sleep(1.0 / max(args.rate, 1.0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
