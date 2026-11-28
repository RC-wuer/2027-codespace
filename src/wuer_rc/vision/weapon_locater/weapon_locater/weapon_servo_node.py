#!/usr/bin/env python3
"""
合并节点: weapon_locater (YOLO检测) + visual_servo (PID视觉伺服)
消除 DDS topic /weapon_locater/centroid 中转, 推理线程直写共享变量给控制循环.

原节点:
  - weapon_locater_node.py  — 读摄像头 + GPU YOLO → /weapon_locater/centroid
  - visual_servo.cpp        — 订阅 centroid → PID → /vision_cmd_vel

合并后:
  - 单一进程, 推理线程 + ROS 控制 timer 共享 mat_dx/mat_dz
  - 保留原 topic 名和 service 名, 下游 bridge / STM32 无需改动
"""
from wuer_config import config_path, model_path as default_model_path

import os
import time
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
import tf2_geometry_msgs

import cv2
import numpy as np

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    HAS_YOLO = False


class WeaponServo(Node):
    def __init__(self):
        super().__init__("weapon_servo")

        # ================================================================
        # 加载 YAML 参数 (防止 node_server 参数泄漏)
        # ================================================================
        import yaml
        self.declare_parameter("yaml_config_path", "")
        yaml_path = self.get_parameter("yaml_config_path").value
        if not yaml_path or "init_node" in str(yaml_path):
            yaml_path = config_path("weapon_locater.yaml")

        yaml_params = {}
        try:
            with open(yaml_path) as f:
                cfg = yaml.safe_load(f)
            yaml_params = cfg.get("weapon_locater", {}).get("ros__parameters", {})
        except Exception:
            pass

        # 控制参数 fallback: 也尝试从 visual_servo.yaml 加载 (兼容旧配置)
        try:
            vs_yaml_path = config_path("visual_servo.yaml")
            with open(vs_yaml_path) as f:
                vs_cfg = yaml.safe_load(f)
            vs_params = vs_cfg.get("visual_servo", {}).get("ros__parameters", {})
            # visual_servo.yaml 的值作为 fallback (weapon_locater.yaml 优先)
            for k, v in vs_params.items():
                yaml_params.setdefault(k, v)
        except Exception:
            pass

        def param(name, default):
            self.declare_parameter(name, yaml_params.get(name, default))
            return self.get_parameter(name).value

        # ---- 检测参数 (原 weapon_locater) ----
        model_path = param("model_path",
                           default_model_path())
        device_path = param("device_path", "/dev/weapon_cam")
        width      = param("width", 1280)
        height     = param("height", 720)
        fps_target = param("fps_target", 100)
        self.target_x    = param("target_x", 640.0)
        self.target_y    = param("target_y", 360.0)
        self.target_area = param("target_area", 100000.0)
        self.min_area    = param("min_area", 5000.0)
        self.max_area    = param("max_area", 200000.0)
        device           = param("device", "0")
        self.show_display = param("show_display", False)
        self.mock         = param("mock", False)

        # ---- 控制参数 (原 visual_servo) ----
        self.Kp_center       = param("Kp_center", 0.001)
        self.Kp_z            = param("Kp_z", 0.001)
        self.Kp_depth        = param("Kp_depth", 0.08)
        self.Kp_yaw          = param("Kp_yaw", 1.5)
        self.Kp_linear       = param("Kp_linear", 0.5)
        self.Ki_linear       = param("Ki_linear", 0.1)
        self.center_deadzone = param("center_deadzone", 400.0)
        self.z_deadzone      = param("z_deadzone", 10.0)
        self.yaw_deadzone    = param("yaw_deadzone", 0.08)
        self.depth_deadzone  = param("depth_deadzone", 0.07)
        self.camera_timeout  = param("camera_timeout", 0.3)
        self.ema_alpha       = param("ema_alpha", 0.3)
        self.vx_max          = param("vx_max", 0.06)
        self.wz_max          = param("wz_max", 0.1)
        self.vy_max          = param("vy_max", 0.05)
        self.vz_max          = param("vz_max", 0.05)
        self.anti_windup     = param("anti_windup_limit", 0.5)
        self.gripper_frame   = param("gripper_frame", "gripper_frame")
        self.target_frame    = param("target_frame", "target_frame")
        control_rate_hz      = param("control_rate_hz", 50.0)
        self.converge_hold_thresh = param("converge_hold_thresh", 25)

        self.dt = 1.0 / control_rate_hz

        # ================================================================
        # YOLO 模型加载 + 摄像头 (mock 模式跳过, 用合成目标代替)
        # ================================================================
        self.model = None
        self.cap = None
        if not self.mock:
            if not HAS_YOLO:
                self.get_logger().fatal("ultralytics not installed")
                raise RuntimeError("ultralytics required")

            device = str(device)
            if device.isdigit():
                device = f"cuda:{device}"
            self._device = device

            model_path = os.path.expanduser(model_path or default_model_path())
            if not os.path.isfile(model_path):
                raise FileNotFoundError("Set model_path or ROBOCON_WEAPON_MODEL to a verified local YOLO weight file")
            self.get_logger().info(f"Loading model: {model_path}  device={device}")
            self.model = YOLO(model_path)
            _ = self.model.predict(
                np.random.default_rng(42).integers(0, 255, (640, 640, 3), dtype=np.uint8),
                device=device, verbose=False)
            self.get_logger().info("Model loaded + warmup done")

            self.cap = cv2.VideoCapture(device_path, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, fps_target)

            actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
            actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            self.get_logger().info(f"Camera {device_path}: {actual_w:.0f}x{actual_h:.0f}")

            if not self.cap.isOpened():
                self.get_logger().fatal(f"Cannot open {device_path}")
                raise RuntimeError("camera open failed")
        else:
            self.get_logger().info("mock 模式: 跳过 YOLO/摄像头, 使用合成移动目标")

        # ================================================================
        # 共享状态 (推理线程 ← → 控制循环)
        # ================================================================
        self._lock = threading.Lock()
        self._mat_dx = 0.0
        self._mat_dz = 0.0
        self._mat_dy = 0.0
        self._mat_dx_filtered = 0.0
        self._mat_dz_filtered = 0.0
        self._mat_dy_filtered = 0.0
        self._filter_init = False
        self._last_camera_time = self.get_clock().now()
        self._camera_fresh = False

        # ================================================================
        # TF
        # ================================================================
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ================================================================
        # 发布者
        # ================================================================
        self.cmd_vel_pub = self.create_publisher(Twist, "/vision_cmd_vel", 10)
        self.converged_pub = self.create_publisher(Bool, "/visual_servo/converged", 10)

        # ================================================================
        # Enable 服务 (保留原接口)
        # ================================================================
        self._enabled = False
        self.enable_srv = self.create_service(
            SetBool, "/visual_servo/enable",
            self._on_enable)

        # ================================================================
        # 控制循环 timer + 推理线程
        # ================================================================
        self._timer = self.create_timer(self.dt, self._control_loop)

        self._running = True
        self._thread = threading.Thread(target=self._inference_loop, daemon=True)
        self._thread.start()

        # ================================================================
        # PI 积分项
        # ================================================================
        self._integral_y = 0.0
        self._prev_wz = 0.0       # wz 变化率限制用
        self._converge_count = 0
        self._was_converged = False

        self.get_logger().info(
            f"weapon_servo ready: Kp_c={self.Kp_center:.4f} Kp_d={self.Kp_depth:.2f} "
            f"Kp_yaw={self.Kp_yaw:.2f} rate={control_rate_hz:.0f} Hz")

    # ====================================================================
    # Enable 服务回调
    # ====================================================================
    def _on_enable(self, req, res):
        self._enabled = req.data
        self._integral_y = 0.0
        self._prev_wz = 0.0
        self._converge_count = 0
        res.success = True
        res.message = "weapon_servo enabled" if self._enabled else "weapon_servo disabled"
        self.get_logger().info(res.message)
        return res

    # ====================================================================
    # 推理线程 (原 weapon_locater)
    # ====================================================================
    def _inference_loop(self):
        if self.mock:
            self._mock_inference_loop()
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().fatal("Failed to read first frame")
            return
        h, w = frame.shape[:2]
        cx0, cy0 = w // 2, h // 2
        r = 320  # 640/2
        x1c, y1c = cx0 - r, cy0 - r
        x2c, y2c = cx0 + r, cy0 + r

        publish_interval = 0.1  # max 10 Hz publish (for logging/debug compat)
        last_publish = time.perf_counter()
        frame_count = 0
        fps_start = time.perf_counter()

        while self._running:
            t_read = time.perf_counter()
            ret, frame = self.cap.read()
            t_read = time.perf_counter() - t_read
            if not ret:
                time.sleep(0.001)
                continue

            crop = frame[y1c:y2c, x1c:x2c]
            t_infer = time.perf_counter()
            results = self.model.predict(crop, device=self._device, verbose=False)
            t_infer = time.perf_counter() - t_infer

            boxes = results[0].boxes
            now = time.perf_counter()

            # 更新共享状态
            with self._lock:
                if boxes is not None and len(boxes) > 0:
                    best_area = 0.0
                    best_dx = 0.0
                    best_dy = 0.0
                    best_dz = 0.0
                    best_cx = 0.0
                    best_cy = 0.0
                    for bb in boxes.xyxy.cpu().numpy():
                        area = (bb[2] - bb[0]) * (bb[3] - bb[1])
                        if area < self.min_area or area > self.max_area:
                            continue
                        if area > best_area:
                            best_area = area
                            best_cx = (bb[0] + bb[2]) / 2.0 + x1c
                            best_cy = (bb[1] + bb[3]) / 2.0 + y1c
                            best_dx = best_cx - self.target_x
                            best_dy = best_cy - self.target_y
                            best_dz = area / self.target_area - 1.0

                    if best_area > 0:
                        self._mat_dx = float(best_dx)
                        self._mat_dz = float(best_dz)
                        self._mat_dy = float(best_dy)

                        # EMA 滤波
                        if not self._filter_init:
                            self._mat_dx_filtered = self._mat_dx
                            self._mat_dz_filtered = self._mat_dz
                            self._mat_dy_filtered = self._mat_dy
                            self._filter_init = True
                        else:
                            self._mat_dx_filtered = (
                                self.ema_alpha * self._mat_dx +
                                (1.0 - self.ema_alpha) * self._mat_dx_filtered)
                            self._mat_dz_filtered = (
                                self.ema_alpha * self._mat_dz +
                                (1.0 - self.ema_alpha) * self._mat_dz_filtered)
                            self._mat_dy_filtered = (
                                self.ema_alpha * self._mat_dy +
                                (1.0 - self.ema_alpha) * self._mat_dy_filtered)

                        self._last_camera_time = self.get_clock().now()
                        self._camera_fresh = True

                    # 日志 (兼容旧行为, 10Hz throttle)
                    if now - last_publish >= publish_interval and best_area > 0:
                        last_publish = now
                        self.get_logger().info(
                            f"detected: cx={best_cx:.1f} cy={best_cy:.1f} "
                            f"mat_dx={best_dx:+.1f} mat_dz={best_dz:+.3f}",
                            throttle_duration_sec=1.0)

            # 可视化
            if self.show_display:
                annotated = cv2.resize(frame, None, fx=0.4, fy=0.4)
                sq_x1, sq_y1 = int(x1c * 0.4), int(y1c * 0.4)
                sq_x2, sq_y2 = int(x2c * 0.4), int(y2c * 0.4)
                tx = int(self.target_x * 0.4)
                cv2.rectangle(annotated, (sq_x1, sq_y1), (sq_x2, sq_y2),
                              (128, 128, 128), 1)
                cv2.line(annotated, (tx, 0), (tx, annotated.shape[0]),
                         (255, 0, 0), 1)
                if boxes is not None and len(boxes) > 0:
                    for bb in boxes.xyxy.cpu().numpy():
                        area = (bb[2] - bb[0]) * (bb[3] - bb[1])
                        if area < self.min_area or area > self.max_area:
                            continue
                        cv2.rectangle(annotated,
                                      (int((bb[0] + x1c) * 0.4), int((bb[1] + y1c) * 0.4)),
                                      (int((bb[2] + x1c) * 0.4), int((bb[3] + y1c) * 0.4)),
                                      (0, 255, 0), 2)
                cv2.imshow("weapon_servo", annotated)
                cv2.waitKey(1)

            frame_count += 1
            if frame_count % 30 == 0:
                elapsed = time.perf_counter() - fps_start
                fps = frame_count / elapsed if elapsed > 0 else 0
                self.get_logger().info(
                    f"FPS: {fps:.1f}  read={t_read*1000:.1f}ms  infer={t_infer*1000:.1f}ms",
                    throttle_duration_sec=2.0)

    # ====================================================================
    # mock 推理线程 (无摄像头时生成合成移动目标, 测试 PID 稳定性)
    # ====================================================================
    def _mock_inference_loop(self):
        self.get_logger().info("mock inference loop started (synthetic target)")
        while self._running:
            t = time.perf_counter()
            # 合成目标: cx/cy 绕中心正弦摆动, area 绕参考面积摆动 → 连续激励 vx/wz/vz
            cx = self.target_x + 200.0 * math.sin(0.5 * t)
            cy = self.target_y + 250.0 * math.sin(0.3 * t)
            area = self.target_area * (1.0 + 0.3 * math.sin(0.2 * t))

            dx = cx - self.target_x
            dy = cy - self.target_y
            dz = area / self.target_area - 1.0

            with self._lock:
                self._mat_dx = float(dx)
                self._mat_dy = float(dy)
                self._mat_dz = float(dz)

                # EMA 滤波 (与真实检测路径一致)
                if not self._filter_init:
                    self._mat_dx_filtered = self._mat_dx
                    self._mat_dy_filtered = self._mat_dy
                    self._mat_dz_filtered = self._mat_dz
                    self._filter_init = True
                else:
                    self._mat_dx_filtered = (
                        self.ema_alpha * self._mat_dx +
                        (1.0 - self.ema_alpha) * self._mat_dx_filtered)
                    self._mat_dy_filtered = (
                        self.ema_alpha * self._mat_dy +
                        (1.0 - self.ema_alpha) * self._mat_dy_filtered)
                    self._mat_dz_filtered = (
                        self.ema_alpha * self._mat_dz +
                        (1.0 - self.ema_alpha) * self._mat_dz_filtered)

                self._last_camera_time = self.get_clock().now()
                self._camera_fresh = True

            time.sleep(0.02)  # ~50Hz, 对齐控制频率

    # ====================================================================
    # TF 误差查询
    # ====================================================================
    def _get_tf_error(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.gripper_frame, self.target_frame,
                rclpy.time.Time(), Duration(seconds=0.1))
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            q = t.transform.rotation
            # yaw from quaternion
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            dyaw = math.atan2(siny, cosy)
            return (dx, dy, dyaw)
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    # ====================================================================
    # 控制循环 (50Hz, 原 visual_servo::control_loop)
    # ====================================================================
    def _control_loop(self):
        if not self._enabled:
            self.cmd_vel_pub.publish(Twist())
            return

        # 读取共享检测状态
        with self._lock:
            cam_age = (self.get_clock().now() - self._last_camera_time).nanoseconds * 1e-9
            cam_ok = self._camera_fresh and (cam_age < self.camera_timeout)
            mat_dx_f = self._mat_dx_filtered
            mat_dz_f = self._mat_dz_filtered
            mat_dy_f = self._mat_dy_filtered

        # TF 误差
        tf_result = self._get_tf_error()
        tf_ok = tf_result is not None
        delta_y_tf = tf_result[1] if tf_ok else 0.0
        delta_yaw_tf = tf_result[2] if tf_ok else 0.0

        cmd = Twist()

        if cam_ok:
            # Crossfade: 偏中心时优先转, 对准后优先前进
            center_factor = 1.0 - abs(mat_dx_f) / self.center_deadzone
            center_factor = max(0.0, min(1.0, center_factor))

            # wz: 中心对准旋转 + yaw 修正
            wz_center = -self.Kp_center * mat_dx_f * (1.0 - center_factor)
            wz_yaw = self.Kp_yaw * delta_yaw_tf if tf_ok else 0.0
            wz_raw = wz_center + wz_yaw
            wz_raw = max(-self.wz_max, min(self.wz_max, wz_raw))

            # 变化率限制: 防止首次检测命中时 wz 瞬间跳变
            max_wz_step = self.wz_max * self.dt * 5.0
            wz_raw = max(self._prev_wz - max_wz_step,
                        min(self._prev_wz + max_wz_step, wz_raw))
            self._prev_wz = wz_raw
            cmd.angular.z = wz_raw

            # vx: 接近速度 (对准后才加速)
            if abs(mat_dz_f) > self.depth_deadzone:
                vx_raw = -self.Kp_depth * mat_dz_f
                cmd.linear.x = max(-self.vx_max,
                                   min(self.vx_max, vx_raw * center_factor))

            # vz: 上下归中 — 比例控制 + 极小死区(z_deadzone)抑制末端反复振荡
            if abs(mat_dy_f) > self.z_deadzone:
                vz_raw = -self.Kp_z * mat_dy_f
                cmd.linear.z = max(-self.vz_max,
                                   min(self.vz_max, vz_raw))

            self.get_logger().info(
                f"[visual] mat_dx={mat_dx_f:+.1f} mat_dy={mat_dy_f:+.1f} "
                f"mat_dz={mat_dz_f:+.3f} | cf={center_factor:.2f} | "
                f"vx={cmd.linear.x:.3f} wz={cmd.angular.z:.3f} vz={cmd.linear.z:.3f} | "
                f"cam_age={cam_age:.2f}s",
                throttle_duration_sec=0.5)
        else:
            self.get_logger().warn(
                f"[visual] camera lost (age={cam_age:.2f}s), zero output",
                throttle_duration_sec=1.0)

        # vy: 来自 TF (camera 没有横向信息)
        if tf_ok:
            err_y = 0.0 if abs(delta_y_tf) < 0.001 else delta_y_tf
            vy = self.Kp_linear * err_y + self.Ki_linear * self._integral_y
            self._integral_y += err_y * self.dt
            self._integral_y = max(-self.anti_windup,
                                   min(self.anti_windup, self._integral_y))
            cmd.linear.y = max(-self.vy_max, min(self.vy_max, vy))

        # 收敛判定
        centered = (1.0 - abs(mat_dx_f) / self.center_deadzone) > 0.9
        yaw_ok = (not tf_ok) or (abs(delta_yaw_tf) < self.yaw_deadzone)
        depth_ok = cam_ok and (abs(mat_dz_f) < self.depth_deadzone)

        if centered and yaw_ok and depth_ok:
            self._converge_count += 1
        else:
            self._converge_count = 0

        converged = self._converge_count >= self.converge_hold_thresh
        if converged != self._was_converged:
            msg = Bool()
            msg.data = converged
            self.converged_pub.publish(msg)
            self.get_logger().info(
                "VISUAL CONVERGED" if converged else "VISUAL LOST CONVERGENCE")
            self._was_converged = converged

        self.cmd_vel_pub.publish(cmd)

    # ====================================================================
    # 清理
    # ====================================================================
    def destroy_node(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WeaponServo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
