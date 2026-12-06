#!/usr/bin/env python3
"""把每个连杆的碰撞网格做**凸分解**，解决 MuJoCo 里"凸包太胖导致相邻连杆穿模"

═══════════════════════════════════════════════════════════════════════════
为什么需要这个
═══════════════════════════════════════════════════════════════════════════
MuJoCo 的 `type="mesh"` 碰撞用的是**凸包**，不是真实网格。实测本机模型：

    pair                    凸包最深处      真实体积 vs 凸包体积
    base_link <-> link1        -3.00 mm
    link1     <-> link2       **-64.46 mm**      link1: 76.5 vs 480 cm³ (6.3x)
    link2     <-> link3       **-68.94 mm**      link2: 见下           (更胖)
    link3     <-> link4        -6.00 mm
    link4     <-> link5       **-43.02 mm**
    link5     <-> link6        +0.00 mm

6~7 cm 不是装配间隙 —— 是凸包把整根弯梁吞进去了。
结果：要么相邻连杆互相弹飞，要么只能把相邻对全排除 —— **那样就会互穿（用户看到的现象）**。

解法：把每根连杆拆成若干**凸块**，每块一个 geom。MuJoCo 对每块再用凸包，
但块本身已经很瘦，所以总包络贴近真实形状。

═══════════════════════════════════════════════════════════════════════════
依赖
═══════════════════════════════════════════════════════════════════════════
    pip install --break-system-packages coacd trimesh fast-simplification

⚠️ 用 --break-system-packages 是因为这台机器是 PEP 668 externally-managed，
   而 mujoco 本身也是装在 ~/.local 里的。

═══════════════════════════════════════════════════════════════════════════
用法
═══════════════════════════════════════════════════════════════════════════
    cd ~/hw_arm/hw_arm_ws/src/hw_arm_mujoco

    # 分解全部连杆（输出到 mjcf/assets/<link>_ch<i>.stl）
    python3 scripts/decompose_collision.py

    # 只做某几根（调参时用）
    python3 scripts/decompose_collision.py --links link1,link2

    # 调参：阈值越小越贴合但块越多
    python3 scripts/decompose_collision.py --threshold 0.06 --max-hulls 48

    # 只报告体积改善，不写文件
    python3 scripts/decompose_collision.py --dry-run

⚠️ 每根连杆约 30~90 s（CoACD 是 MCTS 搜索）。6 根总共 3~10 分钟。

═══════════════════════════════════════════════════════════════════════════
产出之后
═══════════════════════════════════════════════════════════════════════════
`scripts/patch_mjcf_collision.py` 会把 hw_arm.xml 里每个 link 的单个
`<geom mesh="linkN">` 换成 K 个 `<geom mesh="linkN_chN_i">`。
两个脚本分开是因为：
  · 分解慢、只在网格变了才要重跑
  · 打补丁快、每次改 MJCF 都可能重跑
"""

from __future__ import annotations

import argparse
import contextlib
import io
import os
import sys
import time

import numpy as np


def _need(mod, hint):
    try:
        return __import__(mod)
    except ImportError:
        print(f"❌ 缺少 {mod} —— {hint}")
        sys.exit(2)


LINKS = ["link1", "link2", "link3", "link4", "link5", "link6"]


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--assets", default="",
                    help="STL 目录，默认 mjcf/assets")
    ap.add_argument("--links", default=",".join(LINKS),
                    help="要分解的连杆，逗号分隔")
    ap.add_argument("--threshold", type=float, default=0.10,
                    help="CoACD 凹度阈值，越小越贴合（默认 0.10；"
                         "0.05 通常被 max-hulls 卡住达不到）")
    ap.add_argument("--max-hulls", type=int, default=32,
                    help="每根连杆最多几个凸块（默认 32）")
    ap.add_argument("--decimate", type=int, default=0,
                    help="先抽稀到这么多面再去分解（0=不抽；实测对结果影响很小）")
    ap.add_argument("--dry-run", action="store_true", help="不写文件，只看体积")
    args = ap.parse_args()

    trimesh = _need("trimesh", "pip install --break-system-packages trimesh")
    coacd = _need("coacd", "pip install --break-system-packages coacd")

    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    assets = args.assets or os.path.join(here, "mjcf", "assets")
    links = [s.strip() for s in args.links.split(",") if s.strip()]

    print(f"  assets = {assets}")
    print(f"  threshold={args.threshold}  max_hulls={args.max_hulls}  "
          f"decimate={args.decimate or 'off'}")
    print()
    print(f"  {'link':<8}{'面数':>8}{'真实体积':>12}{'单凸包':>11}"
          f"{'CoACD':>11}{'块数':>7}{'比值':>8}{'耗时':>8}")

    total_parts = 0
    for name in links:
        src = os.path.join(assets, f"{name}.stl")
        if not os.path.isfile(src):
            print(f"  {name:<8} ❌ 找不到 {src}")
            continue

        mesh = trimesh.load(src, force="mesh")
        trimesh.repair.fix_normals(mesh)
        n_faces_orig = len(mesh.faces)
        v_real = abs(mesh.volume) / 1000.0        # cm³

        work = mesh
        if args.decimate and len(work.faces) > args.decimate:
            try:
                import fast_simplification  # noqa: F401
                red = 1.0 - args.decimate / len(work.faces)
                v, f = fast_simplification.simplify(
                    work.vertices, work.faces, target_reduction=red)
                work = trimesh.Trimesh(vertices=v, faces=f, process=False)
            except Exception as e:                    # noqa: BLE001
                print(f"  {name}: 抽稀失败（{e}），用原始网格")

        # 单一凸包体积，作为对照
        try:
            hull = work.convex_hull
            v_hull = abs(hull.volume) / 1000.0
        except Exception:                             # noqa: BLE001
            v_hull = float("nan")

        t0 = time.time()
        cm = coacd.Mesh(np.asarray(work.vertices, dtype=np.float64),
                        np.asarray(work.faces, dtype=np.int32))
        # CoACD 往 stdout 打大量日志，吞掉
        with contextlib.redirect_stdout(io.StringIO()):
            parts = coacd.run_coacd(cm, threshold=args.threshold,
                                    max_convex_hull=args.max_hulls)
        el = time.time() - t0

        v_parts = sum(abs(trimesh.Trimesh(vertices=p[0], faces=p[1],
                                          process=False).volume)
                      for p in parts) / 1000.0

        ratio = v_parts / v_real if v_real > 1e-9 else float("nan")
        print(f"  {name:<8}{n_faces_orig:>8}{v_real:>10.1f}cm³"
              f"{v_hull:>9.0f}cm³{v_parts:>9.1f}cm³{len(parts):>7}"
              f"{ratio:>7.2f}x{el:>7.1f}s")

        if not args.dry_run:
            for i, (v, f) in enumerate(parts):
                out = os.path.join(assets, f"{name}_ch{i}.stl")
                trimesh.Trimesh(vertices=v, faces=f,
                                process=False).export(out)
            total_parts += len(parts)
            # 记一个 manifest，patch 脚本靠它知道每根有几块
            with open(os.path.join(assets, f"{name}_ch.txt"), "w") as fh:
                fh.write(f"{len(parts)}\n")

    if args.dry_run:
        print("\n  （--dry-run：没有写任何文件）")
        return 0

    print(f"\n  ✅ 共写出 {total_parts} 个凸块到 {assets}")
    print("  下一步：python3 scripts/patch_mjcf_collision.py")
    return 0


if __name__ == "__main__":
    sys.exit(main())
