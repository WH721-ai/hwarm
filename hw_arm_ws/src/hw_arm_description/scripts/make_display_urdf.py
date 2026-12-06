#!/usr/bin/env python3
"""生成"只给 RViz 看"的第二份 URDF —— 关节零位带偏移，**硬件路径完全不受影响**

═══════════════════════════════════════════════════════════════════════════
为什么需要第二份 URDF
═══════════════════════════════════════════════════════════════════════════
真机和仿真的零位不一致。MuJoCo 那边已经把"当前位姿"重定义成 q=0 了
（见 scripts/rezero_mjcf.py），但 RViz 读的是**主 URDF**。

⚠️ 而主 URDF 同时被三处使用：
     ① robot_state_publisher  -> RViz 显示
     ② ros2_control 的 HwArmHW -> **重力模型**（Pinocchio 加载）
     ③ urdf_to_mjcf.py         -> MuJoCo
   改主 URDF 会连带改掉②的重力模型。实测：joint2 零位偏 343.9° 后，
   重力力矩在一些位形上变化 **0.69 N·m**，而我们的补偿目标只有 0.4 N·m RMS
   —— 等于把重力补偿毁了。

⇒ 所以 RViz 用这份**独立的** URDF，主 URDF 一个字不动。

═══════════════════════════════════════════════════════════════════════════
原理
═══════════════════════════════════════════════════════════════════════════
URDF 里关节零位由 <origin rpy="..."> 决定。要把零位平移 θ（绕关节自身轴）：

    原变换  F，绕本地 z 转 q  ->  F · Rz(q)
    新变换  F' = F · Rz(θ)    ->  F' · Rz(q−θ) = F · Rz(q)

所以 **右乘** Rz(θ)。URDF 的 rpy 是"固定轴"欧拉角，右乘不能在 rpy 上直接加，
必须转成旋转矩阵乘完再转回 rpy。

⚠️ 关节自身轴在 URDF 里恒为 (0,0,1)（本地坐标系），所以"绕关节轴"就是绕本地 z。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    cd ~/hw_arm/hw_arm_ws

    # 用当前 MuJoCo keyframe 的偏移量生成
    python3 src/hw_arm_description/scripts/make_display_urdf.py --from-mjcf

    # 手动指定（度）
    python3 src/hw_arm_description/scripts/make_display_urdf.py \
        --offsets-deg "0 343.896 -11.374 270 -10 0"

    # 验证：新 URDF 在 q=0 时的几何 == 原 URDF 在 q=offsets 时的几何
    python3 src/hw_arm_description/scripts/make_display_urdf.py --verify

    # 删掉，回到单 URDF
    python3 src/hw_arm_description/scripts/make_display_urdf.py --remove
"""

from __future__ import annotations

import argparse
import os
import re
import sys

import numpy as np

JOINTS = [f"joint{i}" for i in range(1, 7)]


def _need_pin():
    try:
        import pinocchio as pin
        return pin
    except ImportError:
        print("❌ 找不到 pinocchio（apt install ros-jazzy-pinocchio）")
        sys.exit(2)


def default_paths():
    ws = os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
    inst = os.path.join(ws, "install", "hw_arm_description", "share",
                        "hw_arm_description", "urdf")
    return (os.path.join(inst, "hw_arm.urdf"),
            os.path.join(inst, "hw_arm_display.urdf"))


def read_mjcf_offsets():
    """从 MuJoCo 的 keyframe 读偏移 —— 但 rezero 之后 keyframe 已经是全 0。

    ⚠️ 所以这里读的是 **rezero 之前** 的备份里的位姿（真正的偏移量）。
       如果备份不存在，就当全 0。
    """
    # ⚠️ mjcf 在**另一个包**里（hw_arm_mujoco），不是 hw_arm_description/mjcf
    here = os.path.dirname(os.path.abspath(__file__))
    mjcf = os.path.join(here, "..", "..", "hw_arm_mujoco", "mjcf", "hw_arm.xml")
    mjcf = os.path.abspath(mjcf)
    # rezero 之后 keyframe 已经是全 0，真正的偏移在 rezero 前的备份里
    bak = mjcf + ".bak_before_rezero"
    src = bak if os.path.isfile(bak) else mjcf
    if not os.path.isfile(src):
        return np.zeros(6), src
    t = open(src, encoding="utf-8").read()
    m = re.search(r'<key name="home"\s+qpos="([^"]*)"', t)
    if not m:
        return np.zeros(6), src
    return np.array([float(x) for x in m.group(1).split()])[:6], src


def apply_offsets(urdf_text, offsets_rad):
    """把每个 joint 的 origin 右乘 Rz(offset)，写回 rpy。"""
    pin = _need_pin()
    out = urdf_text
    changed = []
    for i, jn in enumerate(JOINTS):
        th = float(offsets_rad[i])
        if abs(th) < 1e-12:
            changed.append((jn, None, None))
            continue
        pat = re.compile(
            rf'(<joint\s+name="{jn}"[^>]*>\s*<origin[^>]*rpy=")([^"]*)(")')
        m = pat.search(out)
        if not m:
            print(f"  ⚠️ 找不到 {jn} 的 <origin rpy=...>，跳过")
            changed.append((jn, None, None))
            continue
        old = np.array([float(x) for x in m.group(2).split()])
        R = pin.rpy.rpyToMatrix(old) @ pin.rpy.rpyToMatrix(
            np.array([0.0, 0.0, th]))
        new = pin.rpy.matrixToRpy(R)
        out = out[:m.start(2)] + " ".join(f"{v:.12g}" for v in new) + out[m.end(2):]
        changed.append((jn, old, new))
    return out, changed


def link_poses(urdf_text, q):
    """给定 q，返回每个 link 的世界位姿（用 Pinocchio FK）。"""
    pin = _need_pin()
    import tempfile
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
        f.write(urdf_text)
        p = f.name
    try:
        m = pin.buildModelFromUrdf(p)
        d = m.createData()
        pin.forwardKinematics(m, d, np.asarray(q, dtype=float))
        pin.updateFramePlacements(m, d)
        res = {}
        for fid in range(len(m.frames)):
            nm = m.frames[fid].name
            if m.frames[fid].type == pin.FrameType.BODY:
                res[nm] = (d.oMf[fid].translation.copy(),
                           d.oMf[fid].rotation.copy())
        return res
    finally:
        os.unlink(p)


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default="", help="源 URDF（默认 install 里的 hw_arm.urdf）")
    ap.add_argument("--out", default="", help="输出（默认同目录 hw_arm_display.urdf）")
    ap.add_argument("--offsets-deg", default="",
                    help='6 个偏移（度），如 "0 343.896 -11.374 270 -10 0"')
    ap.add_argument("--from-mjcf", action="store_true",
                    help="从 mjcf 的 rezero 前备份读 keyframe 当偏移")
    ap.add_argument("--verify", action="store_true",
                    help="只验证已有的 hw_arm_display.urdf，不重新生成")
    ap.add_argument("--remove", action="store_true", help="删掉 display URDF")
    args = ap.parse_args()

    src_p, out_p = default_paths()
    src = args.src or src_p
    out = args.out or out_p

    if args.remove:
        if os.path.isfile(out):
            os.remove(out)
            print(f"  ✅ 已删除 {out}")
        else:
            print(f"  —  {out} 本来就不存在")
        return 0

    if args.verify:
        if not os.path.isfile(out):
            print(f"❌ 找不到 {out}，先生成")
            return 2
        if not os.path.isfile(src):
            print(f"❌ 找不到 {src}")
            return 2
        if not args.offsets_deg and not args.from_mjcf:
            print("  ⚠️ --verify 需要同样的偏移量：加 --from-mjcf 或 --offsets-deg")
            return 2

    if not os.path.isfile(src):
        print(f"❌ 找不到源 URDF: {src}")
        print("   先构建：colcon build --packages-select hw_arm_description")
        return 2

    # 偏移量
    if args.offsets_deg.strip():
        off = np.radians([float(x) for x in args.offsets_deg.split()])
    elif args.from_mjcf:
        off, where = read_mjcf_offsets()
        print(f"  偏移来源: {where}")
    else:
        print("❌ 要么给 --offsets-deg，要么给 --from-mjcf")
        return 2
    if len(off) != 6:
        print(f"❌ 偏移量要有 6 个数，收到 {len(off)}")
        return 2

    print("  关节零位偏移：")
    for i, jn in enumerate(JOINTS):
        print(f"    {jn:<8} {np.degrees(off[i]):+10.3f}°  ({off[i]:+.6f} rad)")

    if args.verify:
        # 新 URDF 在 q=0 时的几何  vs  源 URDF 在 q=off 时的几何
        new_text = open(out, encoding="utf-8").read()
        src_text = open(src, encoding="utf-8").read()
        L_new = link_poses(new_text, np.zeros(6))
        L_old = link_poses(src_text, off)
        common = sorted(set(L_new) & set(L_old))
        dmax = 0.0
        rmax = 0.0
        worst = ""
        for nm in common:
            dp = np.linalg.norm(L_new[nm][0] - L_old[nm][0])
            dr = np.abs(L_new[nm][1] - L_old[nm][1]).max()
            if dp > dmax:
                dmax, worst = dp, nm
            rmax = max(rmax, dr)
        print(f"\n  比较 {len(common)} 个 link:")
        print(f"    位置最大差 {dmax*1000:.6f} mm  ({worst})")
        print(f"    姿态矩阵最大差 {rmax:.3e}")
        ok = dmax < 1e-6 and rmax < 1e-5
        print(f"  {'✅ 等价 —— display URDF 可以用' if ok else '❌ 不等价'}")
        return 0 if ok else 1

    src_text = open(src, encoding="utf-8").read()
    new_text, changed = apply_offsets(src_text, off)
    print("\n  joint origin rpy 改动：")
    for jn, o, n in changed:
        if o is None:
            print(f"    {jn:<8} （不变）")
        else:
            print(f"    {jn:<8} {np.round(o,6)}  ->  {np.round(n,6)}")
    open(out, "w", encoding="utf-8").write(new_text)
    print(f"\n  ✅ 已写出 {out}")
    print(f"  ⚠️ 主 URDF 一个字没动：{src}")
    print(f"\n  下一步验证：python3 {os.path.abspath(__file__)} --verify --from-mjcf")
    return 0


if __name__ == "__main__":
    sys.exit(main())
