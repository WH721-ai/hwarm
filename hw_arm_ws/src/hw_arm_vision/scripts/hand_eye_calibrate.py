#!/usr/bin/env python3
"""手眼标定（eye-in-hand）：求 T_tool0_cam

接线与流程见 config/hand_eye.yaml。这个脚本做三件事：
    1. 订阅彩色图 + CameraInfo，用 ChArUco 检测标定板在相机下的位姿
    2. 查 TF 拿 base_link -> tool0
    3. 攒够位姿后用 cv2.calibrateHandEye 求 X，并写回 YAML

⚠️ 这个脚本**不控制机械臂**。你手动（或用 goto_pose.py）把臂摆到不同位姿，
   每摆好一个就回车采样。这样最安全，也最符合本项目的分工约定。

用法：
    # 终端 1：相机
    ros2 launch hw_arm_vision camera.launch.py

    # 终端 2：机器人（要发 TF）
    ros2 launch hw_arm_bringup hw_arm.launch.py ...

    # 终端 3：本脚本
    ros2 run hw_arm_vision hand_eye_calibrate.py --output ~/hw_arm/hw_arm_ws/src/hw_arm_vision/config/hand_eye.yaml

    # 摆位姿 -> 回车 -> 再摆 -> 回车 …… 攒够 --min-poses 后输入 'c' 计算并保存
"""

import argparse
import os
import sys
import threading

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


# ─────────────────────────────────────────────────────────────────────────────
# ChArUco 板构造
# ─────────────────────────────────────────────────────────────────────────────
def build_board(cfg):
    dicts = {
        "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
        "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
        "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
        "DICT_7X7_1000": cv2.aruco.DICT_7X7_1000,
    }
    name = cfg.get("dictionary", "DICT_5X5_100")
    if name not in dicts:
        raise ValueError(f"不支持的字典 {name}，可选：{list(dicts)}")
    aruco_dict = cv2.aruco.getPredefinedDictionary(dicts[name])
    return cv2.aruco.CharucoBoard(
        (int(cfg["squares_x"]), int(cfg["squares_y"])),
        float(cfg["square_length_m"]),
        float(cfg["marker_length_m"]),
        aruco_dict,
    )


# ─────────────────────────────────────────────────────────────────────────────
# 节点
# ─────────────────────────────────────────────────────────────────────────────
class HandEyeNode(Node):
    def __init__(self, cfg, cam_ns, camera_name):
        super().__init__("hw_arm_hand_eye")
        self.board = build_board(cfg["board"])
        self.detector = cv2.aruco.ArucoDetector(
            self.board.getDictionary(), cv2.aruco.DetectorParameters())
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.latest_img = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Image, f"{cam_ns}/color/image_raw", self._on_img, 5)
        self.create_subscription(
            CameraInfo, f"{cam_ns}/color/camera_info", self._on_info, 5)

        self.frames = cfg.get("frames", {})
        self.camera_name = camera_name
        self.get_logger().info(
            f"手眼标定节点就绪：board={cfg['board']['squares_x']}x"
            f"{cfg['board']['squares_y']} dict={cfg['board']['dictionary']}")

    # ── 回调 ──
    def _on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64)
            self.get_logger().info(f"拿到内参 fx={self.K[0,0]:.1f} fy={self.K[1,1]:.1f}")

    def _on_img(self, msg: Image):
        self.latest_img = msg

    # ── 检测 ──
    def detect_board_pose(self):
        """返回 (T_cam_board, 重投影 RMS 像素) 或 (None, None)。"""
        if self.latest_img is None or self.K is None:
            return None, None
        try:
            bgr = self.bridge.imgmsg_to_cv2(self.latest_img, "bgr8")
        except Exception as e:                               # noqa: BLE001
            self.get_logger().warn(f"图像转换失败：{e}")
            return None, None

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None or len(ids) < 4:
            return None, None

        n, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
            corners, ids, gray, self.board)
        if charuco_ids is None or n < 6:
            return None, None

        ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
            charuco_corners, charuco_ids, self.board, self.K, self.D, None, None)
        if not ok:
            return None, None

        # 重投影误差
        obj_pts = self.board.getChessboardCorners()[charuco_ids.flatten()]
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, self.K, self.D)
        rms = float(np.sqrt(np.mean(np.sum(
            (proj.reshape(-1, 2) - charuco_corners.reshape(-1, 2)) ** 2, axis=1))))

        R, _ = cv2.Rodrigues(rvec)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = tvec.flatten()
        return T, rms

    # ── TF ──
    def lookup_tool(self, timeout=2.0):
        """返回 T_base_tool0（4x4）或 None。"""
        base = self.frames.get("base", "base_link")
        tool = self.frames.get("tool", "tool0")
        try:
            tf: TransformStamped = self.tf_buffer.lookup_transform(
                base, tool, Time(), timeout=rclpy.duration.Duration(seconds=timeout))
        except Exception as e:                               # noqa: BLE001
            self.get_logger().warn(f"TF {base} -> {tool} 查不到：{e}")
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        T = np.eye(4)
        T[:3, :3] = _quat_to_R([q.x, q.y, q.z, q.w])
        T[:3, 3] = [t.x, t.y, t.z]
        return T


def _quat_to_R(q):
    x, y, z, w = q
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _R_to_quat(R):
    """旋转矩阵 -> 四元数 xyzw（不依赖 scipy）。"""
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


# ─────────────────────────────────────────────────────────────────────────────
# 主流程
# ─────────────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="eye-in-hand 手眼标定（不控制机械臂）")
    ap.add_argument("--config", default="",
                    help="标定板定义 yaml，默认用本包的 config/hand_eye.yaml")
    ap.add_argument("--output", default="",
                    help="标定结果写到哪里，默认覆盖 --config")
    ap.add_argument("--namespace", default="/d435",
                    help="相机话题前缀，默认 /d435")
    ap.add_argument("--min-poses", type=int, default=12,
                    help="至少几个位姿才能算（默认 12）")
    ap.add_argument("--max-reproj", type=float, default=2.0,
                    help="单次检测重投影误差上限（像素），超过就丢弃")
    args = ap.parse_args()

    from ament_index_python.packages import get_package_share_directory
    cfg_path = args.config or os.path.join(
        get_package_share_directory("hw_arm_vision"), "config", "hand_eye.yaml")
    out_path = args.output or cfg_path

    with open(cfg_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    rclpy.init()
    node = HandEyeNode(cfg, args.namespace.rstrip("/"),
                       cfg.get("frames", {}).get("camera", "d435_color_optical_frame"))
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print(__doc__)
    print(f"  配置：{cfg_path}")
    print(f"  输出：{out_path}")
    print(f"  位姿下限：{args.min_poses}   单次重投影上限：{args.max_reproj} px")
    print("\n摆好一个位姿后按回车采样；输入 c 计算并保存；输入 q 放弃。\n")

    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    max_angle = 0.0

    while True:
        try:
            cmd = input(f"[{len(R_t2c)} 个样本] 回车=采样  c=计算  q=退出 > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break
        if cmd == "q":
            print("放弃，不写文件。")
            return 1
        if cmd == "c":
            break

        T_cam_board, rms = node.detect_board_pose()
        if T_cam_board is None:
            print("  ❌ 没检测到标定板（或角点不足 6 个），换一下角度/距离再试")
            continue
        if rms > args.max_reproj:
            print(f"  ❌ 重投影 {rms:.2f} px 超过 {args.max_reproj}，丢弃")
            continue

        T_base_tool = node.lookup_tool()
        if T_base_tool is None:
            print("  ❌ 查不到 TF（机器人没起？/frame 名不对？）")
            continue

        R_g2b.append(T_base_tool[:3, :3])
        t_g2b.append(T_base_tool[:3, 3])
        R_t2c.append(T_cam_board[:3, :3])
        t_t2c.append(T_cam_board[:3, 3])

        # 姿态多样性检查：与已有样本比旋转角
        if len(R_t2c) >= 2:
            for i in range(len(R_t2c) - 1):
                dR = R_g2b[-1].T @ R_g2b[i]
                ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
                max_angle = max(max_angle, ang)
        print(f"  ✅ 采样 {len(R_t2c)}：重投影 {rms:.2f} px，"
              f"最大位姿夹角 {max_angle:.1f}°")

    if len(R_t2c) < args.min_poses:
        print(f"❌ 只有 {len(R_t2c)} 个样本，少于 {args.min_poses}，不计算。")
        return 1
    if max_angle < 20.0:
        print(f"⚠️ 位姿旋转范围只有 {max_angle:.1f}°，标定结果很可能不准"
              f"（建议至少 30°）")

    print("\n计算中（eye-in-hand: A·X = X·B）...")
    try:
        R_c2g, t_c2g = cv2.calibrateHandEye(
            R_g2b, t_g2b, R_t2c, t_t2c,
            method=cv2.CALIB_HAND_EYE_TSAI,
        )
    except Exception as e:                                   # noqa: BLE001
        print(f"❌ calibrateHandEye 失败：{e}")
        return 1

    T = np.eye(4)
    T[:3, :3] = R_c2g
    T[:3, 3] = t_c2g.flatten()

    # AX=XB 残差
    resid = []
    for i in range(len(R_g2b) - 1):
        A = np.eye(4)
        A[:3, :3] = R_g2b[i].T @ R_g2b[i + 1]
        A[:3, 3] = R_g2b[i].T @ (t_g2b[i + 1] - t_g2b[i])
        B = np.eye(4)
        B[:3, :3] = R_t2c[i] @ R_t2c[i + 1].T
        B[:3, 3] = t_t2c[i] - (R_t2c[i] @ R_t2c[i + 1].T) @ t_t2c[i + 1]
        E = (A @ T) - (T @ B)
        resid.append(np.linalg.norm(E[:3, 3]))
    rms_m = float(np.sqrt(np.mean(np.square(resid)))) if resid else 0.0

    quat = _R_to_quat(T[:3, :3])
    mean_rms = float(np.mean([r for r in [resid]]) if resid else 0.0)

    print("\n──────────── 结果 ────────────")
    print(f"  T_tool0_cam 平移 = [{T[0,3]:+.5f} {T[1,3]:+.5f} {T[2,3]:+.5f}] m")
    print(f"              四元数 = [{quat[0]:+.5f} {quat[1]:+.5f} "
          f"{quat[2]:+.5f} {quat[3]:+.5f}] xyzw")
    print(f"  范数 = {np.linalg.norm(T[:3,3])*1000:.1f} mm")
    print(f"  AX=XB 残差 RMS = {rms_m*1000:.2f} mm   （< 5 mm 算好）")
    print(f"  位姿数 = {len(R_t2c)}，最大夹角 = {max_angle:.1f}°")
    if rms_m > 0.005:
        print("  ⚠️ 残差偏大：多半是位姿太少/旋转太单一/标定板尺寸量错")

    cfg["valid"] = True
    cfg["translation"] = [round(float(v), 6) for v in T[:3, 3]]
    cfg["quaternion"] = [round(float(v), 6) for v in quat]
    cfg["quality"] = {
        "n_poses": len(R_t2c),
        "reproj_rms_px": round(float(mean_rms), 3),
        "handeye_rms_m": round(rms_m, 6),
        "rotation_spread_deg": round(float(max_angle), 1),
        "note": "由 hand_eye_calibrate.py 生成",
    }
    with open(out_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)
    print(f"\n✅ 已写入 {out_path}")

    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
