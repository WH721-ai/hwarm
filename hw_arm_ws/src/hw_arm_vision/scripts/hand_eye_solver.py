#!/usr/bin/env python3
"""手眼标定求解器 —— 纯数学，不依赖 ROS/相机，可离线单测

为什么单独抽出来：
  OpenCV 的 cv2.calibrateHandEye 在**数据退化时不会报错，而是给出错误答案**。
  实测（合成真值 + 噪声）：

    场景                        Tsai      Park      Horaud    Daniilidis  Andreff
    18 位姿 / ±35° / 无噪声      0.00mm   0.00mm    0.00mm    0.00mm      0.00mm
    18 位姿 / ±35° / 有噪声      1.41mm   1.39mm    1.39mm    2.05mm      1.46mm
    18 位姿 / ±8°  / 有噪声      3.64mm   3.92mm    3.91mm    3.45mm      2.77mm
    **18 位姿 / 只绕 z 轴**     **90.3mm** **NaN**  **90.3mm** **2.9e16**  **抛异常**

  ⇒ 单轴退化时，Tsai/Horaud 会给出 **90 mm 的错误答案且不报错**（最危险），
    Park 返回 NaN，Daniilidis 返回天文数字，只有 Andreff 会抛异常。

  所以本模块做的事：
    ① **先检查位姿多样性**（旋转轴覆盖），不达标直接拒绝
    ② **跑全部 5 种方法**，互相交叉验证；分歧大就判失败
    ③ 显式检查 NaN / 非正交 / det≠1 / 天文数字
    ④ 用 **AX=XB 残差中位数**选最优方法（不是盲选 Park）
    ⑤ 返回结构化的诊断信息，让调用方能把"为什么失败"告诉用户

用法：
    from hand_eye_solver import solve_hand_eye, PoseQuality

    X, rep = solve_hand_eye(T_base_gripper_list, T_camera_target_list)
    if not rep.ok:
        print(rep.reason)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

# 五种方法，名字与 cv2 常量对应
METHODS = (
    ("Tsai", cv2.CALIB_HAND_EYE_TSAI),
    ("Park", cv2.CALIB_HAND_EYE_PARK),
    ("Horaud", cv2.CALIB_HAND_EYE_HORAUD),
    ("Daniilidis", cv2.CALIB_HAND_EYE_DANIILIDIS),
    ("Andreff", cv2.CALIB_HAND_EYE_ANDREFF),
)

# 判据（都在合成数据上标定过；改动前先跑 test_hand_eye_solver.py）
MIN_POSES = 10                # 少于这个数结果不可信（OpenCV 只要求 3）
MIN_ROT_SPREAD_DEG = 20.0     # 所有位姿之间的最大旋转夹角
MIN_AXIS_COVER_DEG = 25.0     # 旋转轴在至少两个方向上的最大夹角（防单轴退化）
MAX_RESIDUAL_M = 0.008        # AX=XB 残差中位数上限（8 mm）
MAX_METHOD_SPREAD_M = 0.010   # 五种方法之间的平移分歧上限（10 mm）
MAX_ROTATION_MISMATCH_DEG = 1.5   # 五种方法之间的旋转分歧上限


# ─────────────────────────────────────────────────────────────────────────────
def invert_transform(T: np.ndarray) -> np.ndarray:
    """刚体变换求逆（比 np.linalg.inv 快且更准）。"""
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def rotation_angle_deg(R: np.ndarray) -> float:
    """旋转矩阵对应的旋转角（度）。"""
    c = (np.trace(R) - 1.0) / 2.0
    return float(math.degrees(math.acos(max(-1.0, min(1.0, c)))))


def _is_valid_rotation(R: np.ndarray, tol: float = 1e-4) -> bool:
    if not np.all(np.isfinite(R)):
        return False
    if abs(np.linalg.det(R) - 1.0) > tol:
        return False
    return float(np.linalg.norm(R @ R.T - np.eye(3))) < tol


# ─────────────────────────────────────────────────────────────────────────────
@dataclass
class PoseQuality:
    """位姿多样性诊断 —— 决定"这组数据能不能解"。

    ★ 这是本模块最重要的部分。手眼标定失败 90% 的原因不是算法，
      而是**采集的位姿太单一**（只平移、或只绕一个轴转）。
    """
    n: int = 0
    rot_spread_deg: float = 0.0      # 任意两个位姿之间的最大旋转夹角
    axis_cover_deg: float = 0.0      # 旋转轴之间的最大夹角（<25° 说明只绕一个轴）
    trans_span_m: float = 0.0        # 平移的最远距离
    problems: list = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems


def analyse_poses(T_base_gripper: list[np.ndarray]) -> PoseQuality:
    q = PoseQuality(n=len(T_base_gripper))
    if q.n < 2:
        q.problems.append("位姿少于 2 个")
        return q

    if q.n < MIN_POSES:
        q.problems.append(
            f"位姿只有 {q.n} 个，建议 ≥{MIN_POSES}（OpenCV 只要求 3，但 3 个的结果不可信）")

    # ① 两两旋转夹角
    max_ang = 0.0
    for i in range(q.n):
        for j in range(i + 1, q.n):
            Rij = T_base_gripper[i][:3, :3].T @ T_base_gripper[j][:3, :3]
            max_ang = max(max_ang, rotation_angle_deg(Rij))
    q.rot_spread_deg = max_ang
    if max_ang < MIN_ROT_SPREAD_DEG:
        q.problems.append(
            f"位姿之间的最大旋转只有 {max_ang:.1f}°，要求 ≥{MIN_ROT_SPREAD_DEG}°。"
            "只平移不转姿态，或只小幅晃动，解不出来")

    # ② 旋转轴覆盖：取每个位姿的旋转轴，看它们是否足够分散
    axes = []
    for T in T_base_gripper:
        axis, _ = cv2.Rodrigues(T[:3, :3])
        v = axis.flatten()
        n = np.linalg.norm(v)
        if n > 1e-6:
            axes.append(v / n)
    if len(axes) >= 2:
        # ⚠️ 旋转轴是**无向的**：+z 和 -z 是同一根轴。
        #    早期版本直接算两轴的夹角，于是"只绕 z 轴正反转"会得到 180°，
        #    被误判成"覆盖很好" —— 实际上这正是最典型的单轴退化。
        #    所以取**锐角**：acos(|dot|)。
        cover = 0.0
        for i in range(len(axes)):
            for j in range(i + 1, len(axes)):
                c = abs(float(np.dot(axes[i], axes[j])))
                cover = max(cover, math.degrees(math.acos(min(1.0, c))))
        q.axis_cover_deg = cover
        if cover < MIN_AXIS_COVER_DEG:
            q.problems.append(
                f"旋转轴只覆盖 {cover:.1f}°，要求 ≥{MIN_AXIS_COVER_DEG}°。"
                "**基本只绕一个轴转**，这是最典型的退化，解出来会是错的")

    # ③ 平移跨度
    pts = np.stack([T[:3, 3] for T in T_base_gripper])
    q.trans_span_m = float(np.max(np.linalg.norm(pts - pts.mean(axis=0), axis=1)))
    if q.trans_span_m < 0.03:
        q.problems.append(
            f"位姿的平移跨度只有 {q.trans_span_m*1000:.0f} mm，建议 ≥30 mm")

    return q


# ─────────────────────────────────────────────────────────────────────────────
@dataclass
class SolveReport:
    ok: bool = False
    reason: str = ""
    method: str = ""
    X: np.ndarray | None = None            # T_gripper_camera
    residual_m: float = 0.0                # AX=XB 残差中位数
    residual_max_m: float = 0.0
    method_spread_m: float = 0.0           # 五种方法之间的最大平移分歧
    rotation_spread_deg: float = 0.0
    quality: PoseQuality | None = None
    per_method: dict = field(default_factory=dict)   # name -> (T, residual, err)


def _ax_xb_residuals(T: np.ndarray, T_bg: list[np.ndarray],
                     T_ct: list[np.ndarray]) -> list[float]:
    """AX = XB 残差（米）。

    约定（与 solve_hand_eye 的输入一致）：
        A = inv(T_base_gripper_i) · T_base_gripper_j
        B = T_camera_target_i · inv(T_camera_target_j)
        X = T_gripper_camera
    推导：T_base_target = T_bg · X · T_ct 恒定 ->
          inv(T_bg_j)·T_bg_i · X = X · T_ct_j·inv(T_ct_i)
    """
    errs = []
    n = len(T_bg)
    for i in range(n - 1):
        A = invert_transform(T_bg[i]) @ T_bg[i + 1]
        B = T_ct[i] @ invert_transform(T_ct[i + 1])
        E = (A @ T) - (T @ B)
        errs.append(float(np.linalg.norm(E[:3, 3])))
    return errs


def solve_hand_eye(T_base_gripper: list[np.ndarray],
                   T_camera_target: list[np.ndarray],
                   min_poses: int = MIN_POSES) -> SolveReport:
    """Eye-in-hand 手眼标定。

    参数（记号 T_a_b 表示 **b -> a**，即把 b 系下的点变到 a 系）：
        T_base_gripper  : 机器人 FK 给的 T_base_tool0
        T_camera_target : 视觉/PnP 给的 T_camera_board

    返回：
        SolveReport.X = T_gripper_camera（相机在工具系下的位姿）

    ★ 与直接调 cv2.calibrateHandEye 的区别：
        · 先查位姿多样性，退化直接拒绝（不给你一个 90 mm 的错答案）
        · 五种方法全跑，交叉验证
        · 选 AX=XB 残差最小的那个，而不是盲选
    """
    rep = SolveReport()

    if len(T_base_gripper) != len(T_camera_target):
        rep.reason = (f"两组输入长度不同：{len(T_base_gripper)} vs "
                      f"{len(T_camera_target)}")
        return rep
    if len(T_base_gripper) < 3:
        rep.reason = "OpenCV 至少需要 3 个位姿"
        return rep

    # ① 位姿多样性
    q = analyse_poses(T_base_gripper)
    rep.quality = q
    if len(T_base_gripper) < min_poses or not q.ok:
        rep.reason = "位姿多样性不合格：" + "；".join(q.problems)
        return rep

    # ② 输入合法性
    for k, (Tb, Tc) in enumerate(zip(T_base_gripper, T_camera_target)):
        if not _is_valid_rotation(Tb[:3, :3]) or not _is_valid_rotation(Tc[:3, :3]):
            rep.reason = f"第 {k} 组位姿的旋转矩阵不是合法的旋转矩阵"
            return rep

    # ③ 跑五种方法
    Rg = [T[:3, :3] for T in T_base_gripper]
    tg = [T[:3, 3].reshape(3, 1) for T in T_base_gripper]
    Rt = [T[:3, :3] for T in T_camera_target]
    tt = [T[:3, 3].reshape(3, 1) for T in T_camera_target]

    good = []
    for name, meth in METHODS:
        try:
            Rc, tc = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=meth)
        except cv2.error as e:                       # 退化时的"诚实失败"
            rep.per_method[name] = dict(T=None, err=f"OpenCV 抛异常：{str(e)[:80]}")
            continue
        T = np.eye(4)
        T[:3, :3] = Rc
        T[:3, 3] = np.asarray(tc).flatten()

        # 显式筛掉 NaN / 非正交 / 天文数字
        if not np.all(np.isfinite(T)):
            rep.per_method[name] = dict(T=None, err="结果含 NaN/Inf")
            continue
        if not _is_valid_rotation(T[:3, :3]):
            rep.per_method[name] = dict(
                T=None, err=f"旋转不合法 det={np.linalg.det(T[:3,:3]):.3g}")
            continue
        if np.linalg.norm(T[:3, 3]) > 1.0:            # 相机不可能离工具 1 m 远
            rep.per_method[name] = dict(
                T=None, err=f"平移 {np.linalg.norm(T[:3,3]):.1f} m 明显不合理")
            continue

        res = _ax_xb_residuals(T, T_base_gripper, T_camera_target)
        med = float(np.median(res))
        rep.per_method[name] = dict(T=T, residual=med,
                                    residual_max=float(np.max(res)), err="")
        good.append((name, T, med, float(np.max(res))))

    if not good:
        rep.reason = "五种方法全部失败：" + "；".join(
            f"{k}({v['err']})" for k, v in rep.per_method.items())
        return rep

    # ④ 方法间交叉验证
    ts = np.stack([g[1][:3, 3] for g in good])
    spread_t = float(np.max(np.linalg.norm(ts[:, None, :] - ts[None, :, :], axis=-1)))
    Rs = [g[1][:3, :3] for g in good]
    spread_r = 0.0
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            spread_r = max(spread_r, rotation_angle_deg(Rs[i].T @ Rs[j]))
    rep.method_spread_m = spread_t
    rep.rotation_spread_deg = spread_r

    if spread_t > MAX_METHOD_SPREAD_M:
        rep.reason = (f"五种方法的平移分歧 {spread_t*1000:.1f} mm > "
                      f"{MAX_METHOD_SPREAD_M*1000:.0f} mm，数据不可信。"
                      "多半是位姿太单一，请多换姿态重采")
        return rep
    if spread_r > MAX_ROTATION_MISMATCH_DEG:
        rep.reason = (f"五种方法的旋转分歧 {spread_r:.2f}° > "
                      f"{MAX_ROTATION_MISMATCH_DEG}°，数据不可信")
        return rep

    # ⑤ 选残差最小的
    name, T, med, mx = min(good, key=lambda g: g[2])
    rep.X = T
    rep.method = name
    rep.residual_m = med
    rep.residual_max_m = mx

    if med > MAX_RESIDUAL_M:
        rep.reason = (f"AX=XB 残差中位数 {med*1000:.1f} mm > "
                      f"{MAX_RESIDUAL_M*1000:.0f} mm。检查标定板尺寸是否量错、"
                      "机器人 FK 是否准确")
        return rep

    rep.ok = True
    rep.reason = "ok"
    return rep


# ─────────────────────────────────────────────────────────────────────────────
def format_report(rep: SolveReport) -> str:
    """把诊断信息变成人/agent 都能读的多行文本。"""
    out = []
    q = rep.quality
    if q is not None:
        out.append(f"位姿：{q.n} 个，旋转跨度 {q.rot_spread_deg:.1f}°，"
                   f"旋转轴覆盖 {q.axis_cover_deg:.1f}°，"
                   f"平移跨度 {q.trans_span_m*1000:.0f} mm")
        for p in q.problems:
            out.append(f"  ⚠️ {p}")
    if rep.per_method:
        out.append("各方法：")
        for k, v in rep.per_method.items():
            if v.get("T") is None:
                out.append(f"  {k:<11} ✗ {v.get('err','')}")
            else:
                t = v["T"][:3, 3]
                out.append(f"  {k:<11} t=[{t[0]:+.4f} {t[1]:+.4f} {t[2]:+.4f}] m  "
                           f"残差 {v['residual']*1000:.2f} mm")
    if rep.ok:
        t = rep.X[:3, 3]
        out.append(f"✅ 采用 {rep.method}：T_gripper_camera 平移 = "
                   f"[{t[0]:+.5f} {t[1]:+.5f} {t[2]:+.5f}] m，"
                   f"残差中位 {rep.residual_m*1000:.2f} mm")
    else:
        out.append(f"❌ 失败：{rep.reason}")
    return "\n".join(out)
