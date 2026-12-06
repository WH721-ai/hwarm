#!/usr/bin/env python3
"""把 hw_arm.xml 里每个零件**单个凸包 geom** 换成**凸分解后的多个 geom**

配合 `decompose_collision.py`：那个脚本产出
    mjcf/assets/<link>_ch0.stl ... <link>_ch{K-1}.stl
    mjcf/assets/<link>_ch.txt        （K 的总数）
本脚本把它们接进 MJCF。

═══════════════════════════════════════════════════════════════════════════
为什么要拆
═══════════════════════════════════════════════════════════════════════════
MuJoCo 的 `type="mesh"` 碰撞用**凸包**。实测本机：

    link1 <-> link2  凸包重叠 -64.5 mm
    link2 <-> link3  凸包重叠 -68.9 mm
    link4 <-> link5  凸包重叠 -43.0 mm

6~7 cm 不是装配间隙，是凸包把弯梁整根吞了。结果只能把相邻对全排除，
排除之后相邻连杆就能**互穿**（RViz/MuJoCo 里看到的那种）。

拆成凸块之后每块都很瘦，相邻连杆可以**开启碰撞**，也就不互穿了。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    cd ~/hw_arm/hw_arm_ws/src/hw_arm_mujoco

    # 先看会怎么改（不写文件）
    python3 scripts/patch_mjcf_collision.py --dry-run

    # 真的改（会先备份成 hw_arm.xml.bak_before_decomp）
    python3 scripts/patch_mjcf_collision.py

    # 想退回单凸包
    python3 scripts/patch_mjcf_collision.py --revert
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import sys

LINKS = ["link1", "link2", "link3", "link4", "link5", "link6"]

# 需要保留排除的相邻对（分解后仍然重叠的）。
# ⚠️ 这个列表要靠 patch 之后的实测决定，不能拍脑袋。
#    patch 脚本会把它们写进 <contact>，并打印提示让你去测。
DEFAULT_EXCLUDES = [("base_link", "link1")]


def count_parts(assets, name):
    p = os.path.join(assets, f"{name}_ch.txt")
    if os.path.isfile(p):
        try:
            return int(open(p).read().strip())
        except ValueError:
            return 0
    # 没有 manifest 就数文件
    n = 0
    while os.path.isfile(os.path.join(assets, f"{name}_ch{n}.stl")):
        n += 1
    return n


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--xml", default="", help="默认 mjcf/hw_arm.xml")
    ap.add_argument("--assets", default="", help="默认 mjcf/assets")
    ap.add_argument("--dry-run", action="store_true", help="只看，不写")
    ap.add_argument("--revert", action="store_true",
                    help="从备份恢复（退回单凸包）")
    args = ap.parse_args()

    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    xml = args.xml or os.path.join(here, "mjcf", "hw_arm.xml")
    assets = args.assets or os.path.join(here, "mjcf", "assets")
    bak = xml + ".bak_before_decomp"

    if args.revert:
        if not os.path.isfile(bak):
            print(f"❌ 没有备份 {bak}，退不回去")
            return 2
        shutil.copy(bak, xml)
        print(f"  ✅ 已从备份恢复：{xml}")
        return 0

    if not os.path.isfile(xml):
        print(f"❌ 找不到 {xml}")
        return 2

    parts = {n: count_parts(assets, n) for n in LINKS}
    missing = [n for n, k in parts.items() if k == 0]
    print("  凸块数量：")
    for n in LINKS:
        print(f"    {n:<8} {parts[n]:>3}" + ("  ❌ 没分解" if parts[n] == 0 else ""))
    if missing:
        print(f"\n  ⚠️ 这些连杆还没分解：{missing}")
        print("     先跑：python3 scripts/decompose_collision.py")
        print("     （没分解的连杆保持原样，用单个凸包）")

    src = open(xml, encoding="utf-8").read()

    # ① 加 mesh 资源
    new_assets = []
    for n in LINKS:
        for i in range(parts[n]):
            if f'name="{n}_ch{i}"' in src:
                continue
            new_assets.append(
                f'    <mesh name="{n}_ch{i}" file="assets/{n}_ch{i}.stl" '
                f'scale="0.001 0.001 0.001"/>')
    if new_assets:
        src = src.replace("  </asset>", "\n".join(new_assets) + "\n  </asset>")

    # ② 每个零件：一个 geom -> K 个 geom（沿用原 geom 的 pos/quat/rgba）
    n_replaced = 0
    for name in LINKS:
        if parts[name] == 0:
            continue
        pat = re.compile(rf'[ \t]*<geom name="{name}_collision"[^>]*?/>\n?')
        m = pat.search(src)
        if not m:
            print(f"  ⚠️ {xml} 里找不到 <geom name=\"{name}_collision\">，跳过")
            continue
        whole = m.group(0)
        pos = re.search(r'pos="([^"]*)"', whole)
        quat = re.search(r'quat="([^"]*)"', whole)
        rgba = re.search(r'rgba="([^"]*)"', whole)
        indent = whole[:len(whole) - len(whole.lstrip())]
        pos_s = pos.group(1) if pos else "0 0 0"
        quat_s = quat.group(1) if quat else "1 0 0 0"
        rgba_s = rgba.group(1) if rgba else "0.5 0.5 0.5 1"
        sub = []
        for i in range(parts[name]):
            sub.append(
                f'{indent}<geom name="{name}_c{i}" pos="{pos_s}" quat="{quat_s}" '
                f'type="mesh" conaffinity="1" rgba="{rgba_s}" mesh="{name}_ch{i}"/>')
        src = src[:m.start()] + "\n".join(sub) + "\n" + src[m.end():]
        n_replaced += 1

    # ③ <contact> 排除对（先只留 base_link<->link1，其余靠实测决定）
    if "<contact>" not in src:
        blk = ["", "  <contact>"]
        for a, b in DEFAULT_EXCLUDES:
            blk.append(f'    <exclude body1="{a}" body2="{b}"/>')
        blk += ["  </contact>", ""]
        src = src.replace("  <actuator>", "\n".join(blk) + "  <actuator>")

    if args.dry_run:
        print(f"\n  （--dry-run：会替换 {n_replaced} 个 geom，"
              f"新增 {len(new_assets)} 个 mesh 资源，没有写文件）")
        return 0

    if not os.path.isfile(bak):
        shutil.copy(xml, bak)
        print(f"  备份 -> {bak}")
    open(xml, "w", encoding="utf-8").write(src)
    print(f"\n  ✅ 已改 {xml}")
    print(f"     替换 {n_replaced} 个 geom，新增 {len(new_assets)} 个 mesh")
    print("\n  ⚠️ 下一步必须实测：现在相邻连杆**会互相碰撞**了。")
    print("     跑 scripts/check_selfcollision.py 看还有哪些对重叠，")
    print("     重叠的再往 <contact> 里加 exclude。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
