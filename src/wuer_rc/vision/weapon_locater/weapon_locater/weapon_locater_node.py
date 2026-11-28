#!/usr/bin/env python3
"""ROS2 node: YOLO pipe detection, GPU-accelerated with dedicated inference thread."""
from wuer_config import config_path, model_path as default_model_path

import os
import time
import threading
import rclpy
from rclpy.node import Node
from interfaces_vis.msg import Position
import cv2
import numpy as np

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    HAS_YOLO = False


class WeaponLocater(Node):
    def __init__(self):
        super().__init__("weapon_locater")

        # 加载 YAML 参数 (防止 node_server 参数泄漏)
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
            self.get_logger().info(f"Loaded {len(yaml_params)} params from {yaml_path}")
        except Exception as e:
            self.get_logger().warn(f"Failed to load YAML: {e}, using defaults")

        def param(name, default):
            self.declare_parameter(name, yaml_params.get(name, default))
            return self.get_parameter(name).value

        model_path = param("model_path", default_model_path())
        device_path = param("device_path", "/dev/weapon_cam")
        width = param("width", 1280)
        height = param("height", 720)
        fps_target = param("fps_target", 100)
        publish_rate = param("publish_rate", 10.0)
        self.target_x = param("target_x", 640.0)
        self.target_area = param("target_area", 100000.0)
        self.min_area = param("min_area", 5000.0)
        self.max_area = param("max_area", 200000.0)
        device = param("device", "0")
        self.show_display = param("show_display", False)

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
        # Warm-up: single inference to compile CUDA kernels + cache predictor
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
        self.get_logger().info(
            f"Camera {device_path}: {actual_w:.0f}x{actual_h:.0f}")

        if not self.cap.isOpened():
            self.get_logger().fatal(f"Cannot open {device_path}")
            raise RuntimeError("camera open failed")

        self.centroid_pub = self.create_publisher(Position,
            "/weapon_locater/centroid", 10)

        # Dedicated inference thread (not ROS2 timer)
        self._running = True
        self._thread = threading.Thread(target=self._inference_loop, daemon=True)
        self._thread.start()

        self.get_logger().info("weapon_locater ready")

    def _inference_loop(self):
        """Dedicated thread: read camera -> GPU inference -> publish."""
        frame_count = 0
        fps_start = time.perf_counter()
        last_publish = time.perf_counter()
        publish_interval = 1.0 / 10.0  # publish at most 10 Hz

        # Precompute crop region once (camera resolution is fixed)
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().fatal("Failed to read first frame")
            return
        h, w = frame.shape[:2]
        cx0, cy0 = w // 2, h // 2
        r = 320  # 640 / 2
        x1c, y1c = cx0 - r, cy0 - r
        x2c, y2c = cx0 + r, cy0 + r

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
            if boxes is not None and len(boxes) > 0:
                now = time.perf_counter()
                if now - last_publish >= publish_interval:
                    last_publish = now
                    for bb in boxes.xyxy.cpu().numpy():
                        cx = (bb[0] + bb[2]) / 2.0 + x1c
                        cy = (bb[1] + bb[3]) / 2.0 + y1c
                        area = (bb[2] - bb[0]) * (bb[3] - bb[1])
                        if area < self.min_area or area > self.max_area:
                            continue
                        dx = cx - self.target_x
                        dz = area / self.target_area - 1.0

                        print(f"[weapon] cx={cx:.1f} cy={cy:.1f} mat_dx={dx:+.1f} mat_dz={dz:+.3f}", flush=True)
                        self.get_logger().info(
                            f"detected: cx={cx:.1f} cy={cy:.1f} mat_dx={dx:+.1f} mat_dz={dz:+.3f}",
                            throttle_duration_sec=1.0)

                        p = Position()
                        p.x = float(cx)
                        p.y = float(cy)
                        p.mat_dx = float(dx)
                        p.mat_dz = float(dz)
                        self.centroid_pub.publish(p)

            if self.show_display:
                annotated = cv2.resize(frame, None, fx=0.4, fy=0.4)
                sq_x1 = int(x1c * 0.4)
                sq_y1 = int(y1c * 0.4)
                sq_x2 = int(x2c * 0.4)
                sq_y2 = int(y2c * 0.4)
                tx = int(self.target_x * 0.4)
                cv2.rectangle(annotated, (sq_x1, sq_y1), (sq_x2, sq_y2), (128, 128, 128), 1)
                cv2.line(annotated, (tx, 0), (tx, annotated.shape[0]), (255, 0, 0), 1)
                if boxes is not None and len(boxes) > 0:
                    for bb in boxes.xyxy.cpu().numpy():
                        vx1, vy1 = int((bb[0] + x1c) * 0.4), int((bb[1] + y1c) * 0.4)
                        vx2, vy2 = int((bb[2] + x1c) * 0.4), int((bb[3] + y1c) * 0.4)
                        cv2.rectangle(annotated, (vx1, vy1), (vx2, vy2), (0, 255, 0), 2)
                        cv2.circle(annotated, ((vx1 + vx2) // 2, (vy1 + vy2) // 2),
                                   3, (0, 0, 255), -1)
                cv2.imshow("weapon_locater", annotated)
                cv2.waitKey(1)

            frame_count += 1
            if frame_count % 30 == 0:
                elapsed = time.perf_counter() - fps_start
                fps = frame_count / elapsed if elapsed > 0 else 0
                self.get_logger().info(
                    f"FPS: {fps:.1f}  read={t_read*1000:.1f}ms  infer={t_infer*1000:.1f}ms",
                    throttle_duration_sec=2.0)

    def destroy_node(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WeaponLocater()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
