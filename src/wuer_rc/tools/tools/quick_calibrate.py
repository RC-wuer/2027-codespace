#!/usr/bin/env python3
"""
Quick calibration tool: read map->base_link TF and store map_x, map_y points.

Usage:
    python3 quick_calibrate.py [--output param/temp_map_points.yaml]

Controls:
    ENTER / SPACE  -- store current (map_x, map_y)
    S              -- save points to YAML file
    C              -- clear all stored points
    Q / ESC        -- quit
"""

from wuer_config import runtime_path
import os
import sys

# Suppress OpenCV Qt font noise during import (ROS cv_bridge pulls in cv2 highgui)
_stderr_backup = os.dup(2)
_devnull = os.open(os.devnull, os.O_WRONLY)
os.dup2(_devnull, 2)
try:
    import rclpy
finally:
    os.dup2(_stderr_backup, 2)
    os.close(_stderr_backup)
    os.close(_devnull)
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import tkinter as tk
from tkinter import ttk
import yaml
import os
import argparse
import threading
import time


class QuickCalibrate(Node):
    def __init__(self, output_path: str):
        super().__init__('quick_calibrate')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.x = 0.0
        self.y = 0.0
        self.pose_valid = False

        self.output_path = output_path
        self.points = []

    def update_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1))
            self.x = t.transform.translation.x
            self.y = t.transform.translation.y
            self.pose_valid = True
        except Exception:
            self.pose_valid = False

    def store_point(self):
        if not self.pose_valid:
            return
        self.points.append((self.x, self.y))
        self.get_logger().info(f"Stored #{len(self.points)}: ({self.x:.4f}, {self.y:.4f})")

    def clear_points(self):
        self.points.clear()
        self.get_logger().info("Cleared all points")

    def save_yaml(self):
        if not self.points:
            return
        data = {"points": [[round(p[0], 4), round(p[1], 4)] for p in self.points]}
        os.makedirs(os.path.dirname(self.output_path) or ".", exist_ok=True)
        with open(self.output_path, 'w') as f:
            yaml.dump(data, f, default_flow_style=None, allow_unicode=True)
        self.get_logger().info(f"Saved {len(self.points)} points to {self.output_path}")
        return True


class App:
    def __init__(self, node: QuickCalibrate):
        self.node = node
        self.flash_store = 0.0
        self.flash_save = 0.0

        self.root = tk.Tk()
        self.root.title("Quick Calibrate")
        self.root.geometry("640x500")
        self.root.configure(bg="#1e1e1e")
        self.root.protocol("WM_DELETE_WINDOW", self.on_quit)

        # --- TF status ---
        self.status_label = tk.Label(
            self.root, text="NO TF", font=("monospace", 12, "bold"),
            fg="#ff4444", bg="#1e1e1e", anchor="e")
        self.status_label.place(x=520, y=10, width=110, height=24)

        # --- Current position ---
        self.pos_label = tk.Label(
            self.root, text="Waiting for TF...",
            font=("monospace", 22, "bold"), fg="#ffffff", bg="#1e1e1e", anchor="w")
        self.pos_label.place(x=20, y=50, width=600, height=40)

        # --- Store button ---
        self.btn = tk.Button(
            self.root, text="STORE  [ENTER]",
            font=("monospace", 18, "bold"), fg="#ffffff", bg="#3a3a3a",
            activebackground="#00aa00", activeforeground="#ffffff",
            relief="raised", bd=3, command=self.on_store)
        self.btn.place(x=120, y=120, width=400, height=55)

        # --- Stored count ---
        self.count_label = tk.Label(
            self.root, text="Stored: 0 points",
            font=("monospace", 12), fg="#aaaaaa", bg="#1e1e1e", anchor="w")
        self.count_label.place(x=20, y=200, width=300, height=24)

        # --- Points list ---
        list_frame = tk.Frame(self.root, bg="#2a2a2a", highlightbackground="#444444",
                              highlightthickness=1)
        list_frame.place(x=20, y=230, width=600, height=200)

        self.list_text = tk.Text(
            list_frame, font=("monospace", 11), fg="#cccccc", bg="#2a2a2a",
            relief="flat", state="disabled", wrap="none")
        self.list_text.pack(fill="both", expand=True, padx=2, pady=2)

        # --- Help bar ---
        help_frame = tk.Frame(self.root, bg="#1e1e1e")
        help_frame.place(x=10, y=442, width=620, height=50)

        tk.Label(help_frame, text="ENTER:Store  S:Save  C:Clear  Q:Quit",
                 font=("monospace", 10), fg="#777777", bg="#1e1e1e").pack(side="left")
        tk.Label(help_frame, text=f"-> {node.output_path}",
                 font=("monospace", 9), fg="#666666", bg="#1e1e1e").pack(side="right")

        # --- Key bindings ---
        self.root.bind("<Return>", lambda e: self.on_store())
        self.root.bind("<space>", lambda e: self.on_store())
        self.root.bind("<s>", lambda e: self.on_save())
        self.root.bind("<S>", lambda e: self.on_save())
        self.root.bind("<c>", lambda e: self.on_clear())
        self.root.bind("<C>", lambda e: self.on_clear())
        self.root.bind("<q>", lambda e: self.on_quit())
        self.root.bind("<Q>", lambda e: self.on_quit())
        self.root.bind("<Escape>", lambda e: self.on_quit())

        self.running = True
        self._update_loop()

    def _update_loop(self):
        if not self.running:
            return
        rclpy.spin_once(self.node, timeout_sec=0.01)
        self.node.update_pose()
        self._refresh_display()
        # Flash effects
        now = time.time()
        if now - self.flash_store < 0.3:
            self.btn.configure(bg="#00aa00")
        else:
            self.btn.configure(bg="#3a3a3a")
        self.root.after(30, self._update_loop)

    def _refresh_display(self):
        if self.node.pose_valid:
            self.status_label.configure(text="TF OK", fg="#00ff00")
            self.pos_label.configure(
                text=f"X: {self.node.x:.4f}    Y: {self.node.y:.4f}")
        else:
            self.status_label.configure(text="NO TF", fg="#ff4444")
            self.pos_label.configure(text="Waiting for TF...")

        n = len(self.node.points)
        self.count_label.configure(text=f"Stored: {n} points")

        self.list_text.configure(state="normal")
        self.list_text.delete("1.0", "end")
        show = self.node.points[-15:]  # last 15
        start_idx = n - len(show) + 1
        for i, (px, py) in enumerate(show):
            self.list_text.insert("end", f"#{start_idx + i:2d}  ({px:.4f}, {py:.4f})\n")
        self.list_text.configure(state="disabled")

    def on_store(self):
        if self.node.pose_valid:
            self.node.store_point()
            self.flash_store = time.time()
            self._refresh_display()

    def on_save(self):
        if self.node.save_yaml():
            self.flash_save = time.time()

    def on_clear(self):
        self.node.clear_points()
        self._refresh_display()

    def on_quit(self):
        self.running = False
        if self.node.points:
            self.node.save_yaml()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="Quick TF-based map point calibration")
    parser.add_argument('--output', default=runtime_path('temp_map_points.yaml'),
                        help='Output YAML path')
    args = parser.parse_args()

    rclpy.init()
    node = QuickCalibrate(args.output)

    print(f"\n{'='*60}")
    print(f"  Quick Calibrate — store map->base_link (x,y) points")
    print(f"  Output: {args.output}")
    print(f"  ENTER/SPACE: store | S: save | C: clear | Q: quit")
    print(f"{'='*60}\n")

    # Spin ROS in background thread so tkinter main thread runs smoothly
    ros_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    ros_thread.start()

    app = App(node)
    app.root.mainloop()

    rclpy.shutdown()
    print(f"Done. {len(node.points)} points saved to {args.output}")


if __name__ == "__main__":
    main()
