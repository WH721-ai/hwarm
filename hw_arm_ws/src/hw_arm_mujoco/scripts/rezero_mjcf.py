#!/usr/bin/env python3
"""把 MuJoCo 的"当前位姿"重新定义成 q=0，并把限位一起平移

═══════════════════════════════════════════════════════════════════════════
为什么需要这个
═══════════════════════════════════════════════════════════════════════════
真机和仿真的零位不一致。用户选定：**把仿真现在显示的这个位姿，当作新的 q=0**，
然后各关节的限位跟着一起平移。**硬件（真机、ros2_control、主 URDF）一律不动。**

⚠️ MuJoCo 没有"关节零位偏移"这种东西：
   `<joint ref="...">` 字段只影响弹簧/阻尼/驱动器的参考点，
   不影响 qpos、运动学、FK（实测验证过，jnt_range 和几何都不变）。
   所以只能从**运动学结构**上改。

═══════════════════════════════════════════════════════════════════════════
原理
═══════════════════════════════════════════════════════════════════════════
设某个 body 相对父级的固定变换是 F，它绕本地 z 轴转 q。
世界变换 = parent · F · Rz(q)。

要让"q = q0"这个物理位姿变成"q' = 0"，同时世界变换不变：

    parent · F · Rz(q0) = parent · F'  ·  Rz(0)
    =>  F' = F · Rz(q0)          （右乘，不是左乘）

F = (pos, quat)，绕本地 z 转不移动原点，所以：
    pos'  = pos                    （不变）
    quat' = quat ⊗ quat(Rz(q0))    （Hamilton 积，右乘）

子 body 的 pos/quat 是**相对本 body 坐标系**表达的，
而本 body 的世界坐标系（在 q=q0 时）完全没变，所以子 body 不用动。

限位一起平移： new_range = old_range − q0

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    cd ~/hw_arm/hw_arm_ws/src/hw_arm_mujoco

    # 先看会改成什么样（不写文件）
    python3 scripts/rezero_mjcf.py --dry-run

    # 真的改（自动备份 hw_arm.xml.bak_before_rezero）
    python3 scripts/rezero_mjcf.py

    # 从备份恢复
    python3 scripts/rezero_mjcf.py --revert

⚠️ 每次跑都会读**当前 keyframe** 当作新零位，所以：
   · 先把位姿摆成你想当零位的样子
   · 再跑这个脚本
   · 跑完位姿的显示完全不变（q 全变成 0），但关节读数变了
"""

from __future__ import annotations

import argparse
import math
import os
import re
import shutil
import sys


def quat_from_axis_z(angle):
    """绕 z 轴转 angle 的四元数 (w, x, y, z)。"""
    return (math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0))


def quat_mul(a, b):
    """Hamilton 积 a ⊗ b，(w,x,y,z) 顺序（MuJoCo 约定）。"""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--xml", default="",
                    help="默认 mjcf/hw_arm.xml")
    ap.add_argument("--dry-run", action="store_true", help="只看，不写")
    ap.add_argument("--revert", action="store_true", help="从备份恢复")
    args = ap.parse_args()

    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    xml = args.xml or os.path.join(here, "mjcf", "hw_arm.xml")
    bak = xml + ".bak_before_rezero"

    if args.revert:
        if not os.path.isfile(bak):
            print(f"❌ 没有备份 {bak}")
            return 2
        shutil.copy(bak, xml)
        print(f"  ✅ 已从备份恢复 {xml}")
        return 0

    if not os.path.isfile(xml):
        print(f"❌ 找不到 {xml}")
        return 2

    text = open(xml, encoding="utf-8").read()

    # ── 1. 从 keyframe 读当前位姿 ──
    km = re.search(r'<key name="home"\s+qpos="([^"]*)"', text)
    if not km:
        print("❌ 找不到 <key name=\"home\" qpos=\"...\"> —— 先摆好位姿")
        return 2
    q0 = [float(x) for x in km.group(1).split()]
    if len(q0) != 6:
        print(f"❌ keyframe 有 {len(q0)} 个数，应该是 6")
        return 2

    print("  当前位姿（将被定义成 q=0）：")
    print("    " + "  ".join(f"{math.degrees(v):+9.3f}°" for v in q0))
    print("    " + "  ".join(f"{v:+9.5f} " for v in q0))
    print()

    # ── 2. 逐个 body：quat 右乘 Rz(q0)，joint range 平移 ──
    lines = text.split("\n")
    n_body = n_range = 0
    for i in range(6):
        link = f"link{i+1}"
        jname = f"joint{i+1}"
        ang = q0[i]

        # 找这个 body 的起始行
        bi = next((k for k, l in enumerate(lines)
                   if re.search(rf'<body name="{link}"', l)), None)
        if bi is None:
            print(f"  ⚠️ 找不到 <body name=\"{link}\">，跳过")
            continue

        # 2a. body 的 quat
        mb = re.search(r'quat="([^"]*)"', lines[bi])
        if not mb:
            # 没有 quat 属性 -> 插入一个
            if abs(ang) > 1e-12:
                lines[bi] = lines[bi].replace(
                    f'name="{link}"', f'name="{link}" quat="1 0 0 0"', 1)
                mb = re.search(r'quat="([^"]*)"', lines[bi])
            else:
                mb = None
        if mb and abs(ang) > 1e-12:
            qo = [float(x) for x in mb.group(1).split()]
            qn = quat_mul(tuple(qo), quat_from_axis_z(ang))
            # 归一化
            n = math.sqrt(sum(v * v for v in qn))
            qn = tuple(v / n for v in qn)
            lines[bi] = (lines[bi][:mb.start(1)]
                         + " ".join(f"{v:.7g}" for v in qn)
                         + lines[bi][mb.end(1):])
            n_body += 1
            print(f"  {link:<6} quat 左乘前 = ({mb.group(1).strip()})")
            print(f"  {'':<6} quat 改后   = ({' '.join(f'{v:.7g}' for v in qn)})")

        # 2b. joint 的 range
        ji = next((k for k in range(bi, min(bi + 6, len(lines)))
                   if f'<joint name="{jname}"' in lines[k]), None)
        if ji is None:
            print(f"  ⚠️ 找不到 {jname} 的 joint 行")
            continue
        mr = re.search(r'range="([^"]*)"', lines[ji])
        if not mr:
            print(f"  ⚠️ {jname} 没有 range 属性，跳过限位平移")
            continue
        lo, hi = (float(x) for x in mr.group(1).split())
        nlo, nhi = lo - ang, hi - ang
        lines[ji] = (lines[ji][:mr.start(1)]
                     + f"{nlo:.6g} {nhi:.6g}"
                     + lines[ji][mr.end(1):])
        n_range += 1
        print(f"  {jname:<7} range {math.degrees(lo):+9.2f}° ~ {math.degrees(hi):+9.2f}°"
              f"  ->  {math.degrees(nlo):+9.2f}° ~ {math.degrees(nhi):+9.2f}°")

    # ── 3. keyframe 全 0 ──
    text2 = "\n".join(lines)
    text2 = re.sub(r'(<key name="home"\s+qpos=")[^"]*(")',
                   r'\g<1>' + " ".join(["0.000000000"] * 6) + r'\g<2>', text2)

    print(f"\n  共改 {n_body} 个 body 的 quat，{n_range} 个 joint 的 range")
    print(f"  keyframe -> 全 0")

    if args.dry_run:
        print("\n  （--dry-run：没有写文件）")
        return 0

    if not os.path.isfile(bak):
        shutil.copy(xml, bak)
        print(f"  备份 -> {bak}")
    open(xml, "w", encoding="utf-8").write(text2)
    print(f"\n  ✅ 已写入 {xml}")
    print("  ⚠️ 下一步必须验证：q 全 0 时的几何，和改之前 q=q0 时**完全一样**。")
    print("     跑：python3 scripts/check_rezero.py")
    return 0


if __name__ == "__main__":
    sys.exit(main())
