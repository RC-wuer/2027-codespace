#!/usr/bin/env python3
"""
标定工具：在已知位姿下点击画面中正方形的 4 个角点，
通过 PnP 解算正方形在 map 系下的 3D 位姿并保存。

操作: 按 c 进入标定 → 依次点击 4 个角点 → 自动保存
      按 q 退出

依赖: rclpy, tf2_ros, cv2
"""

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import cv2
import numpy as np
import math
import json
import os
import yaml


# ==================== ROS2 位姿 ====================
class PoseNode(Node):
    def __init__(self):
        super().__init__('calibrate_square')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.x = 0.0; self.y = 0.0; self.z = 0.0
        self.qx = 0.0; self.qy = 0.0; self.qz = 0.0; self.qw = 1.0
        self.valid = False

    def update(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1))
            self.x = t.transform.translation.x
            self.y = t.transform.translation.y
            self.z = t.transform.translation.z
            self.qx = t.transform.rotation.x
            self.qy = t.transform.rotation.y
            self.qz = t.transform.rotation.z
            self.qw = t.transform.rotation.w
            self.valid = True
        except Exception:
            self.valid = False

    def get_T(self) -> np.ndarray:
        """4x4 map→base_link"""
        qx, qy, qz, qw = self.qx, self.qy, self.qz, self.qw
        R = np.array([
            [1-2*qy*qy-2*qz*qz, 2*qx*qy-2*qz*qw,     2*qx*qz+2*qy*qw],
            [2*qx*qy+2*qz*qw,   1-2*qx*qx-2*qz*qz,   2*qy*qz-2*qx*qw],
            [2*qx*qz-2*qy*qw,   2*qy*qz+2*qx*qw,     1-2*qx*qx-2*qy*qy]
        ])
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [self.x, self.y, self.z]
        return T


# ==================== 标定收集器 ====================
class ClickCollector:
    def __init__(self):
        self.points = []

    def callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(self.points) < 4:
            self.points.append((x, y))
            print(f"  角点 {len(self.points)}/4: ({x}, {y})")

    def draw(self, img):
        for i, pt in enumerate(self.points):
            cv2.circle(img, pt, 6, (0, 255, 255), -1)
            cv2.putText(img, str(i+1), (pt[0]+10, pt[1]-5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        if len(self.points) >= 2:
            for i in range(len(self.points)-1):
                cv2.line(img, self.points[i], self.points[i+1], (0, 255, 255), 2)
        if len(self.points) == 4:
            cv2.line(img, self.points[3], self.points[0], (0, 255, 0), 2)
            cv2.putText(img, "Press any key to confirm / ESC to retry", (10, img.shape[0]-15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    def get_sorted(self) -> np.ndarray:
        pts = np.array(self.points, dtype=np.float32)
        center = pts.mean(axis=0)
        angles = np.arctan2(pts[:, 1] - center[1], pts[:, 0] - center[0])
        return pts[np.argsort(angles)]

    def is_done(self): return len(self.points) == 4
    def reset(self): self.points = []


# ==================== 主程序 ====================
def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--param', default='', help='YAML config path')
    parser.add_argument('--output', default='square_calib.json', help='output calib file')
    args = parser.parse_args()

    rclpy.init()
    node = PoseNode()

    # ---- 加载参数 ----
    default_cfg = {
        'camera': {'device': '/dev/cam_2k', 'width': 1280, 'height': 1024, 'fps': 200},
        'intrinsics': {'fx': 340.0, 'fy': 340.0, 'cx': 640.0, 'cy': 360.0},
        'extrinsics': {'x': 0.2, 'y': 0.0, 'z': 0.3, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0},
        'square_size_mm': 350.0,
    }
    cfg = default_cfg
    if args.param and os.path.exists(args.param):
        with open(args.param) as f:
            cfg.update(yaml.safe_load(f))

    cam = cfg['camera']
    intr = cfg['intrinsics']
    ext = cfg['extrinsics']
    L = cfg['square_size_mm']

    K = np.array([[intr['fx'], 0, intr['cx']],
                  [0, intr['fy'], intr['cy']],
                  [0, 0, 1]], dtype=np.float64)

    # 正方形 3D 模型
    square_3d = np.array([[0,0,0], [L,0,0], [L,L,0], [0,L,0]], dtype=np.float32)

    # camera → base_link 固定外参
    cr, cp, cy = map(math.radians, [ext['roll'], ext['pitch'], ext['yaw']])
    R_cb = np.array([
        [math.cos(cy)*math.cos(cp),
         math.cos(cy)*math.sin(cp)*math.sin(cr)-math.sin(cy)*math.cos(cr),
         math.cos(cy)*math.sin(cp)*math.cos(cr)+math.sin(cy)*math.sin(cr)],
        [math.sin(cy)*math.cos(cp),
         math.sin(cy)*math.sin(cp)*math.sin(cr)+math.cos(cy)*math.cos(cr),
         math.sin(cy)*math.sin(cp)*math.cos(cr)-math.cos(cy)*math.sin(cr)],
        [-math.sin(cp),
         math.cos(cp)*math.sin(cr),
         math.cos(cp)*math.cos(cr)]
    ])
    t_cb = np.array([ext['x'], ext['y'], ext['z']])
    T_camera_base = np.eye(4); T_camera_base[:3,:3] = R_cb; T_camera_base[:3,3] = t_cb

    def inv(T):
        R, t = T[:3,:3], T[:3,3]
        Ti = np.eye(4); Ti[:3,:3] = R.T; Ti[:3,3] = -R.T @ t
        return Ti

    T_base_camera = inv(T_camera_base)

    cap = cv2.VideoCapture(cam['device'])
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam['width'])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam['height'])
    cap.set(cv2.CAP_PROP_FPS, cam['fps'])
    if not cap.isOpened():
        print("无法打开摄像头"); rclpy.shutdown(); return

    collector = ClickCollector()
    cv2.namedWindow("Calibrate Square")
    cv2.setMouseCallback("Calibrate Square", collector.callback)

    calibrating = False
    captured_T_map_base = None
    print("=" * 50)
    print("正方形标定工具")
    print(f"  正方形边长: {L:.0f}mm  输出: {args.output}")
    print("  c = 标定  q = 退出")
    print("=" * 50)

    while rclpy.ok():
        ret, frame = cap.read()
        if not ret: break
        rclpy.spin_once(node, timeout_sec=0.001)
        node.update()
        T_map_base = node.get_T()

        vis = frame.copy()

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('c') and not calibrating and node.valid:
            calibrating = True; collector.reset()
            captured_T_map_base = T_map_base.copy()
            print(f"标定模式 - 请点击正方形4个角点 (左上→右上→右下→左下)")
            print(f"  当前位姿: ({node.x:.3f}, {node.y:.3f}, yaw={math.degrees(math.atan2(node.qz*2, node.qw*2)):.1f}°)")
        elif calibrating and collector.is_done():
            # 等待确认
            key2 = cv2.waitKey(0) & 0xFF
            if key2 == 27:  # ESC 重来
                collector.reset(); print("重试")
                continue
            # PnP
            img_pts = collector.get_sorted()
            T_map_cam = captured_T_map_base @ T_base_camera
            ret_pnp, rvec, tvec = cv2.solvePnP(square_3d, img_pts, K, None)
            if ret_pnp:
                R_sq, _ = cv2.Rodrigues(rvec)
                T_cam_sq = np.eye(4); T_cam_sq[:3,:3] = R_sq; T_cam_sq[:3,3] = tvec.flatten()
                T_map_sq = T_map_cam @ T_cam_sq
                calib = {'T_map_square': T_map_sq.tolist(), 'square_size_mm': L}
                with open(args.output, 'w') as f:
                    json.dump(calib, f, indent=2)
                print(f"标定完成! 已保存到 {args.output}")
                print(f"  T_map_square (正方形在map系位姿):")
                print(f"  pos=({T_map_sq[0,3]:.3f}, {T_map_sq[1,3]:.3f}, {T_map_sq[2,3]:.3f})")
            else:
                print("PnP 解算失败!")
            collector.reset(); calibrating = False

        # 绘制
        if calibrating:
            collector.draw(vis)
            cv2.putText(vis, "CALIBRATING", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        pose_str = f"({node.x:.2f}, {node.y:.2f})" if node.valid else "NO TF"
        cv2.putText(vis, f"Pose: {pose_str}  c=calib q=quit",
                    (10, vis.shape[0]-15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)

        cv2.imshow("Calibrate Square", cv2.resize(vis, (640, 512)))

    cap.release(); cv2.destroyAllWindows()
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
