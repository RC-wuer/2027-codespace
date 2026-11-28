#!/usr/bin/env python3
"""gui_server: WebSocket <-> ROS2 bridge with state aggregation."""
from wuer_config import config_path, runtime_path

import asyncio
import json
import os
import re
import subprocess
import threading
from pathlib import Path
from typing import Any, Dict, List, Set

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

import websockets
from websockets.server import WebSocketServerProtocol
import yaml

from interfaces_vis.msg import (
    FromSTM32,
    MapArea1,
    MapArea2,
    MapArea3,
    MapperState,
    NodeStateList,
    Pose2D,
    ToSTM32,
    VisControl,
    WaypointList,
)
from interfaces_vis.srv import NavigateWaypoint, NodeServer, SetChannel, SetMap, SetStopControl, SkipWaypoint, StartNav
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import SetBool


STATUS_MAP = {0: "STOPPED", 1: "RUNNING", 2: "STARTING", 3: "STOPPING", 4: "ERROR"}
MAPPER_STATE_MAP = {0: "IDLE", 1: "MAPPING", 2: "CONTROLLED", 3: "FINISHED", 4: "RESTARTED"}
CHANNEL_MAP = {0: "nav2", 1: "simple", 2: "stop", 3: "vision"}


class GuiServerNode(Node):
    YAML_PATH = Path(runtime_path("config/mapper_vision.yaml"))
    INIT_YAML_PATH = Path(config_path("init_node.yaml"))

    def __init__(self, port: int = 1200):
        super().__init__("gui_server")
        self.declare_parameter("port", port)
        self.port = self.get_parameter("port").get_parameter_value().integer_value

        # ---- cached state (thread-safe via lock) ----
        self._lock = threading.Lock()
        self._yaml_lock = threading.Lock()
        self._nodes: List[Dict[str, Any]] = []
        self._stm32_sent: Dict[str, Any] = {}
        self._stm32_received: Dict[str, Any] = {}
        self._nav_mode: str = "nav2"
        self._mapper_state: str = "IDLE"
        self._robot_pose: Dict[str, float] = {"x": 0, "y": 0, "yaw": 0}
        self._robot_pose_map: Dict[str, float] = {"x": 0, "y": 0, "yaw": 0}
        self._waypoints: List[Dict[str, float]] = []
        self._map_area1: List[int] = [0, 0, 0, 0, 0, 0]
        self._map_area2: List[int] = [0] * 12
        self._map_area3: List[int] = [0] * 9

        # ---- group definitions (loaded from init_node.yaml) ----
        self._groups: Dict[str, List[str]] = self._load_group_defs()

        # ---- load initial map state from YAML (before any DDS messages arrive) ----
        self._load_initial_maps()

        # ---- ROS2 subscriptions ----
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._sub_node_state = self.create_subscription(
            NodeStateList, "/node_server/state", self._cb_node_state, qos
        )
        self._sub_to_stm32 = self.create_subscription(
            ToSTM32, "/bridge/stm32", self._cb_to_stm32, qos
        )
        self._sub_from_stm32 = self.create_subscription(
            FromSTM32, "/stm32", self._cb_from_stm32, qos
        )
        self._sub_vis_control = self.create_subscription(
            VisControl, "/vis_control", self._cb_vis_control, qos
        )
        self._sub_mapper_state = self.create_subscription(
            MapperState, "/mapper/state", self._cb_mapper_state, qos
        )
        self._sub_robot_pose = self.create_subscription(
            Pose2D, "/navigation/robot_pose", self._cb_robot_pose, qos
        )
        self._sub_robot_pose_map = self.create_subscription(
            Pose2D, "/navigation/robot_pose_map", self._cb_robot_pose_map, qos
        )
        self._sub_waypoints = self.create_subscription(
            WaypointList, "/gui/waypoints", self._cb_waypoints, 10
        )
        self._sub_map_area1 = self.create_subscription(
            MapArea1, "/map/area1", self._cb_map_area1, qos
        )
        self._sub_map_area2 = self.create_subscription(
            MapArea2, "/map/area2", self._cb_map_area2, qos
        )
        self._sub_map_area3 = self.create_subscription(
            MapArea3, "/map/area3", self._cb_map_area3, qos
        )

        # ---- ROS2 service clients ----
        self._srv_set_map = self.create_client(SetMap, "/mapper/set_map")
        self._srv_set_channel = self.create_client(SetChannel, "/bridge/set_channel")
        self._srv_set_stop = self.create_client(SetStopControl, "/bridge/set_stop_control")
        self._srv_set_params = self.create_client(SetParameters, "/mapper_vision/set_parameters")
        self._srv_manage = self.create_client(NodeServer, "/manage_node")
        self._srv_skip = self.create_client(SkipWaypoint, "/mapper/skip_waypoint")
        self._srv_start_nav = self.create_client(StartNav, "/mapper/start_nav")
        self._srv_test_nav = self.create_client(NavigateWaypoint, "/navigation/navigate_waypoint")
        self._srv_enable_servo = self.create_client(SetBool, "/visual_servo/enable")

        # replan sequence counter (incremented each replan to trigger mapper callback)
        self._replan_seq = 0

        self.get_logger().info(f"gui_server initialized, port={port}")

    # ==================== ROS2 callbacks ====================

    def _cb_node_state(self, msg: NodeStateList):
        nodes = []
        for n in msg.nodes:
            nodes.append({
                "package": n.package,
                "node": n.node,
                "as_plugin": n.as_plugin,
                "status": STATUS_MAP.get(n.status, f"UNKNOWN({n.status})"),
            })
        with self._lock:
            self._nodes = nodes

    def _cb_to_stm32(self, msg: ToSTM32):
        with self._lock:
            self._stm32_sent = {
                "linear_x": round(msg.linear_x, 2),
                "linear_y": round(msg.linear_y, 2),
                "angular_z": round(msg.angular_z, 2),
                "arm_action": msg.arm_action,
                "move_z": msg.move_z,
            }

    def _cb_from_stm32(self, msg: FromSTM32):
        with self._lock:
            self._stm32_received = {
                "action_success": msg.action_success,
                "time": round(msg.time, 3),
            }

    def _cb_vis_control(self, msg: VisControl):
        mode = CHANNEL_MAP.get(msg.cmd_vel_channel, f"unknown({msg.cmd_vel_channel})")
        with self._lock:
            self._nav_mode = mode

    def _cb_mapper_state(self, msg: MapperState):
        state = MAPPER_STATE_MAP.get(msg.state, f"UNKNOWN({msg.state})")
        with self._lock:
            self._mapper_state = state

    def _cb_robot_pose(self, msg: Pose2D):
        with self._lock:
            self._robot_pose = {"x": msg.x, "y": msg.y, "yaw": msg.yaw}

    def _cb_robot_pose_map(self, msg: Pose2D):
        with self._lock:
            self._robot_pose_map = {"x": msg.x, "y": msg.y, "yaw": msg.yaw}

    def _cb_waypoints(self, msg: WaypointList):
        waypoints = [{"x": w.x, "y": w.y, "yaw": w.yaw} for w in msg.waypoints]
        with self._lock:
            self._waypoints = waypoints

    def _cb_map_area1(self, msg: MapArea1):
        with self._lock:
            self._map_area1 = [int(x) for x in msg.map]

    def _cb_map_area2(self, msg: MapArea2):
        with self._lock:
            self._map_area2 = [int(x) for x in msg.map]

    def _cb_map_area3(self, msg: MapArea3):
        with self._lock:
            self._map_area3 = [int(x) for x in msg.map]

    # ==================== state snapshot ====================

    def _load_initial_maps(self) -> None:
        """Read map_area1/2/3 from YAML on startup so GUI never shows blank."""
        try:
            content = self.YAML_PATH.read_text()
        except Exception as e:
            self.get_logger().warn(f"Cannot read {self.YAML_PATH} for initial maps: {e}")
            return

        for area_name, arr_len in [("map_area1", 6), ("map_area2", 12), ("map_area3", 9)]:
            pattern = re.compile(rf"{area_name}\s*:\s*\[([^\]]*)\]")
            m = pattern.search(content)
            if not m:
                self.get_logger().warn(f"YAML: {area_name} not found")
                continue
            body = m.group(1)
            try:
                values = [int(x.strip()) for x in body.split(",") if x.strip() != ""]
            except ValueError as e:
                self.get_logger().warn(f"YAML {area_name}: parse error {e}")
                continue
            if len(values) != arr_len:
                self.get_logger().warn(f"YAML {area_name}: expected {arr_len} values, got {len(values)}")
                continue
            if area_name == "map_area1":
                self._map_area1 = values
            elif area_name == "map_area2":
                self._map_area2 = values
            elif area_name == "map_area3":
                self._map_area3 = values
            self.get_logger().info(f"Initial {area_name} loaded from YAML: {values}")

    def _load_group_defs(self) -> Dict[str, List[str]]:
        """Parse init_node.yaml to get group→node_keys mapping."""
        groups: Dict[str, List[str]] = {}
        try:
            config = yaml.safe_load(self.INIT_YAML_PATH.read_text())
            for gname, entries in config.get("node_server", {}).get("groups", {}).items():
                keys = []
                for entry in entries:
                    pkg = entry.get("package", "")
                    node = entry.get("node", entry.get("launch_file", ""))
                    if pkg and node:
                        keys.append(f"{pkg}/{node}")
                groups[gname] = keys
            self.get_logger().info(f"Loaded {len(groups)} groups from YAML: {list(groups.keys())}")
        except Exception as e:
            self.get_logger().error(f"Failed to load {self.INIT_YAML_PATH}: {e}")
        return groups

    def _compute_group_status(self, nodes: List[Dict[str, Any]]) -> Dict[str, str]:
        """Compute each group's status from the current node list.
        Args: nodes: list of {package, node, status, ...} dicts
        Returns: {group_name: "running"|"partial"|"stopped"}"""
        running: Set[str] = {f"{n['package']}/{n['node']}" for n in nodes if n.get("status") == "RUNNING"}

        result: Dict[str, str] = {}
        for gname, keys in self._groups.items():
            if not keys:
                result[gname] = "stopped"
                continue
            running_count = sum(1 for k in keys if k in running)
            if running_count == len(keys):
                result[gname] = "running"
            elif running_count > 0:
                result[gname] = "partial"
            else:
                result[gname] = "stopped"
        return result

    def get_state(self) -> dict:
        with self._lock:
            nodes_snapshot = list(self._nodes)
            result = {
                "op": "state_update",
                "nodes": nodes_snapshot,
                "stm32_sent": dict(self._stm32_sent),
                "stm32_received": dict(self._stm32_received),
                "nav_mode": self._nav_mode,
                "mapper_state": self._mapper_state,
                "robot_pose": dict(self._robot_pose),
                "robot_pose_map": dict(self._robot_pose_map),
                "waypoints": list(self._waypoints),
                "map_area1": list(self._map_area1),
                "map_area2": list(self._map_area2),
                "map_area3": list(self._map_area3),
            }
        result["group_status"] = self._compute_group_status(nodes_snapshot)
        return result

    # ==================== command handlers ====================

    async def handle_set_map(self, data: dict) -> dict:
        block_id = data.get("block_id", 0)
        kfs_type = data.get("kfs_type", 0)
        is_red = data.get("is_red", True)
        map_area = data.get("map_area", 2)

        self.get_logger().info(f"handle_set_map: area={map_area} block={block_id} val={kfs_type} is_red={is_red}")

        # area=1: weapon case buttons — directly update YAML, no service call needed
        if map_area == 1:
            self._update_yaml_block(map_area, block_id, kfs_type)
            # Also update local cache so GUI state broadcast reflects the change immediately
            idx = block_id - 1
            with self._lock:
                if 0 <= idx < len(self._map_area1):
                    self._map_area1[idx] = kfs_type
            return {"op": "set_map_response", "block_id": block_id, "state": "success"}

        # area=2: field floor blocks — YAML always updated directly; service call is
        # optional (only triggers mapper replan when mapper is running)
        self._update_yaml_block(map_area, block_id, kfs_type)

        if self._srv_set_map.wait_for_service(timeout_sec=1.0):
            req = SetMap.Request()
            req.map_area = map_area
            req.index = block_id - 1  # GUI uses 1-indexed, mapper uses 0-indexed
            req.value = kfs_type
            req.is_red = is_red

            future = self._srv_set_map.call_async(req)
            while not future.done():
                await asyncio.sleep(0.05)

            success = future.result().success
            self.get_logger().info(f"set_map service result: success={success}")

        return {"op": "set_map_response", "block_id": block_id, "state": "success"}

    def _update_yaml_block(self, map_area: int, block_id: int, kfs_type: int) -> None:
        yaml_key = f"map_area{map_area}"
        yaml_idx = block_id - 1  # GUI uses 1-indexed, YAML uses 0-indexed

        self.get_logger().info(f"YAML update req: key={yaml_key} idx={yaml_idx} val={kfs_type} path={self.YAML_PATH}")

        with self._yaml_lock:
            try:
                content = self.YAML_PATH.read_text()
            except Exception as e:
                self.get_logger().warn(f"Failed to read YAML for update: {e}")
                return

            pattern = re.compile(rf"({yaml_key}\s*:\s*\[)([^\]]*)\]")
            m = pattern.search(content)
            if not m:
                self.get_logger().warn(f"YAML key '{yaml_key}' not found in file (content first 500 chars: {content[:500]})")
                return

            prefix = m.group(1)
            body = m.group(2)
            elems = [x.strip() for x in body.split(",")]
            self.get_logger().info(f"YAML matched: prefix='{prefix}' body='{body}' elems={elems}")

            if yaml_idx < 0 or yaml_idx >= len(elems):
                self.get_logger().warn(f"YAML index {yaml_idx} out of range for '{yaml_key}' (len={len(elems)})")
                return

            elems[yaml_idx] = str(kfs_type)
            new_line = prefix + ", ".join(elems) + "]"
            content = content[:m.start()] + new_line + content[m.end():]

            try:
                self.YAML_PATH.write_text(content)
                self.get_logger().info(f"YAML written: {yaml_key}[{yaml_idx}] = {kfs_type}")
            except Exception as e:
                self.get_logger().error(f"Failed to write YAML: {e}")

    async def _reload_mapper_config(self, is_red: bool) -> None:
        """Trigger mapper_vision to reload its YAML config."""
        if not self._srv_set_params.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("reload_mapper_config: mapper_vision not available")
            return
        p_reload = Parameter("reload_config", Parameter.Type.BOOL, True)
        p_is_red = Parameter("is_red", Parameter.Type.BOOL, is_red)
        req = SetParameters.Request()
        req.parameters = [p_is_red.to_parameter_msg(), p_reload.to_parameter_msg()]
        future = self._srv_set_params.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)
        self.get_logger().info(f"reload_mapper_config: is_red={is_red} → {future.result().results}")

    async def handle_set_is_red(self, data: dict) -> dict:
        is_red = data.get("is_red", True)
        # Set is_red on all areas via SetMap service
        req = SetMap.Request()
        req.map_area = 2
        req.index = 0
        req.value = 0
        req.is_red = is_red

        if not self._srv_set_map.wait_for_service(timeout_sec=1.0):
            return {"op": "set_is_red_response", "state": "error",
                    "is_red": is_red, "error": "service unavailable"}

        future = self._srv_set_map.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)

        if future.result().success:
            self._update_yaml_is_red(is_red)

        return {"op": "set_is_red_response", "state": "success", "is_red": is_red}

    def _update_yaml_is_red(self, is_red: bool) -> None:
        with self._yaml_lock:
            try:
                content = self.YAML_PATH.read_text()
            except Exception as e:
                self.get_logger().warn(f"Failed to read YAML for is_red update: {e}")
                return

            new_val = "true" if is_red else "false"
            new_content = re.sub(
                r"(\s*is_red:\s*)(true|false)",
                rf"\1{new_val}",
                content,
                count=1,
            )

            if new_content == content:
                self.get_logger().warn("YAML: is_red field not found")
                return

            try:
                self.YAML_PATH.write_text(new_content)
                self.get_logger().info(f"YAML updated: is_red = {is_red}")
            except Exception as e:
                self.get_logger().error(f"Failed to write YAML: {e}")

    async def handle_set_channel(self, data: dict) -> dict:
        channel = data.get("channel", 0)
        if not self._srv_set_channel.wait_for_service(timeout_sec=1.0):
            return {"op": "set_channel_response", "state": "error",
                    "error": "service unavailable"}

        req = SetChannel.Request()
        req.channel = channel
        future = self._srv_set_channel.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)

        return {"op": "set_channel_response", "state": "success" if future.result().success else "error"}

    async def handle_set_stop(self, data: dict) -> dict:
        stop = data.get("stop", True)
        if not self._srv_set_stop.wait_for_service(timeout_sec=1.0):
            return {"op": "set_stop_response", "state": "error",
                    "error": "service unavailable"}

        req = SetStopControl.Request()
        req.stop = stop
        future = self._srv_set_stop.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)

        return {"op": "set_stop_response", "state": "success" if future.result().success else "error"}

    async def handle_replan(self, data: dict) -> dict:
        is_red = data.get("is_red", True)
        self._replan_seq += 1
        seq = self._replan_seq
        self.get_logger().info(f"[REPLAN] start: is_red={is_red} seq={seq}")
        loop = asyncio.get_event_loop()

        # run blocking wait_for_service in executor so asyncio stays responsive
        ready = await loop.run_in_executor(
            None, lambda: self._srv_set_params.wait_for_service(timeout_sec=2.0))
        if not ready:
            self.get_logger().warn("[REPLAN] FAIL: mapper_vision service not available")
            return {"op": "replan_response", "state": "error",
                    "is_red": is_red, "error": "mapper_vision not available"}

        self.get_logger().info(f"[REPLAN] sending replan_seq={seq}")
        p_is_red = Parameter("is_red", Parameter.Type.BOOL, is_red)
        p_seq = Parameter("replan_seq", Parameter.Type.INTEGER, seq)
        req = SetParameters.Request()
        req.parameters = [p_is_red.to_parameter_msg(), p_seq.to_parameter_msg()]
        future = self._srv_set_params.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)

        results = future.result().results
        self.get_logger().info(f"[REPLAN] DONE: is_red={is_red} seq={seq}")
        return {"op": "replan_response", "state": "success", "is_red": is_red}

    async def _manage_group(self, group: str, action: int) -> dict:
        """action=4 启动组, action=5 停止组"""
        action_name = "start" if action == 4 else "stop"
        try:
            if not self._srv_manage.wait_for_service(timeout_sec=1.0):
                return {"op": "manage_group_response", "group": group, "state": "error",
                        "error": "node_server not available"}
            req = NodeServer.Request()
            req.action = action
            req.package_name = group
            req.node_name = ""
            req.as_plugin = False
            future = self._srv_manage.call_async(req)
            deadline = self.get_clock().now() + rclpy.duration.Duration(seconds=10)
            while not future.done():
                await asyncio.sleep(0.05)
                if self.get_clock().now() > deadline:
                    self.get_logger().error(f"manage_group {action_name} '{group}' timed out")
                    return {"op": "manage_group_response", "group": group, "state": "error",
                            "error": "timeout after 10s"}
            result = future.result()
            state = "success" if result.success else "error"
            self.get_logger().info(f"manage_group {action_name} '{group}': {state}")
            return {"op": "manage_group_response", "group": group, "state": state}
        except Exception as e:
            self.get_logger().error(f"manage_group {action_name} '{group}' exception: {e}")
            return {"op": "manage_group_response", "group": group, "state": "error",
                    "error": str(e)}

    async def handle_start_group(self, data: dict) -> dict:
        group = data.get("group", "")
        if not group:
            return {"op": "manage_group_response", "group": "", "state": "error",
                    "error": "group name required"}
        self.get_logger().info(f"Starting group '{group}'")
        return await self._manage_group(group, 4)

    async def handle_stop_group(self, data: dict) -> dict:
        group = data.get("group", "")
        if not group:
            return {"op": "manage_group_response", "group": "", "state": "error",
                    "error": "group name required"}
        self.get_logger().info(f"Stopping group '{group}'")
        return await self._manage_group(group, 5)

    async def handle_start_follow(self, data: dict) -> dict:
        """视觉跟随模式: 起 vision 组(weapon_servo_node) → 使能伺服 → 切通道到 VISION(3)"""
        self.get_logger().info("[follow] starting visual follow mode")

        # 1. 启动 vision 组 (weapon_servo_node + simple_movement)
        grp = await self._manage_group("vision", 4)
        if grp.get("state") != "success":
            return {"op": "start_follow_response", "state": "error",
                    "error": grp.get("error", "start vision group failed")}

        # 2. 等视觉伺服就绪 (YOLO 模型加载可能需数秒)
        loop = asyncio.get_event_loop()
        ready = await loop.run_in_executor(
            None, lambda: self._srv_enable_servo.wait_for_service(timeout_sec=10.0))
        if not ready:
            self.get_logger().warn("[follow] /visual_servo/enable not available")
            return {"op": "start_follow_response", "state": "error",
                    "error": "visual_servo not available"}

        # 3. 使能视觉伺服
        req = SetBool.Request()
        req.data = True
        future = self._srv_enable_servo.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)
        if not future.result().success:
            return {"op": "start_follow_response", "state": "error",
                    "error": "enable failed"}

        # 4. 切 bridge 通道到 VISION(3)
        await self.handle_set_channel({"channel": 3})

        self.get_logger().info("[follow] visual follow mode started (channel=3)")
        return {"op": "start_follow_response", "state": "success", "channel": 3}

    async def handle_stop_follow(self, data: dict) -> dict:
        """停止视觉跟随: 失能伺服 → 切通道到 STOP(2)"""
        self.get_logger().info("[follow] stopping visual follow mode")

        # 1. 失能视觉伺服 (服务可能已不存在, 容错)
        if self._srv_enable_servo.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = False
            future = self._srv_enable_servo.call_async(req)
            while not future.done():
                await asyncio.sleep(0.05)

        # 2. 切通道到 STOP(2) 急停
        await self.handle_set_channel({"channel": 2})

        self.get_logger().info("[follow] visual follow mode stopped")
        return {"op": "stop_follow_response", "state": "success"}

    async def handle_skip_waypoint(self, data: dict) -> dict:
        if not self._srv_skip.wait_for_service(timeout_sec=1.0):
            return {"op": "skip_waypoint_response", "state": "error",
                    "error": "mapper_vision not available"}
        req = SkipWaypoint.Request()
        future = self._srv_skip.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)
        result = future.result()
        return {"op": "skip_waypoint_response",
                "state": "success" if result.success else "error",
                "message": result.message}

    async def handle_start_nav(self, data: dict) -> dict:
        area = int(data.get("area", 2))
        self.get_logger().info(f"start_nav: area={area}")
        loop = asyncio.get_event_loop()
        ready = await loop.run_in_executor(
            None, lambda: self._srv_start_nav.wait_for_service(timeout_sec=2.0))
        if not ready:
            return {"op": "start_nav_response", "state": "error",
                    "error": "mapper_vision not available"}
        req = StartNav.Request()
        req.area = area
        future = self._srv_start_nav.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)
        result = future.result()
        return {"op": "start_nav_response",
                "state": "success" if result.success else "error",
                "err_code": result.err_code}

    async def handle_test_nav(self, data: dict) -> dict:
        target_x = float(data.get("target_x", 0))
        target_y = float(data.get("target_y", 0))
        target_yaw = float(data.get("target_yaw", 0))
        mode = int(data.get("mode", 0))
        action = int(data.get("action", 0))

        self.get_logger().info(f"test_nav: x={target_x} y={target_y} yaw={target_yaw} mode={mode} action={action}")

        if not self._srv_test_nav.wait_for_service(timeout_sec=1.0):
            return {"op": "test_nav_response", "state": "error",
                    "error": "navigation_control not available"}

        req = NavigateWaypoint.Request()
        req.target_x = target_x
        req.target_y = target_y
        req.target_yaw = target_yaw
        req.mode = mode
        req.action = action
        future = self._srv_test_nav.call_async(req)
        while not future.done():
            await asyncio.sleep(0.05)
        result = future.result()
        return {"op": "test_nav_response",
                "state": "success" if result.success else "error",
                "message": result.message}

    async def handle_run_script(self, data: dict) -> dict:
        return {"op": "run_script_response", "name": data.get("name", ""),
                "state": "error", "error": "Legacy shell restart removed. Manage this launch from its terminal; use group controls for nodes."}

    async def dispatch(self, raw: str) -> str | None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return json.dumps({"op": "error", "message": "invalid json"})

        op = data.get("op", "")
        try:
            if op == "replan":
                result = await self.handle_replan(data)
            elif op == "set_map":
                result = await self.handle_set_map(data)
            elif op == "set_is_red":
                result = await self.handle_set_is_red(data)
            elif op == "set_channel":
                result = await self.handle_set_channel(data)
            elif op == "set_stop":
                result = await self.handle_set_stop(data)
            elif op == "start_group":
                result = await self.handle_start_group(data)
            elif op == "stop_group":
                result = await self.handle_stop_group(data)
            elif op == "start_follow":
                result = await self.handle_start_follow(data)
            elif op == "stop_follow":
                result = await self.handle_stop_follow(data)
            elif op == "run_script":
                result = await self.handle_run_script(data)
            elif op == "skip_waypoint":
                result = await self.handle_skip_waypoint(data)
            elif op == "start_nav":
                result = await self.handle_start_nav(data)
            elif op == "test_nav":
                result = await self.handle_test_nav(data)
            else:
                result = {"op": "error", "message": f"unknown op: {op}"}
        except Exception as e:
            self.get_logger().error(f"dispatch '{op}' exception: {e}")
            result = {"op": "error", "message": str(e)}

        return json.dumps(result)


# ==================== websocket server ====================

class GuiWebSocketServer:
    def __init__(self, node: GuiServerNode, port: int = 1200):
        self._node = node
        self._port = port
        self._clients: Set[WebSocketServerProtocol] = set()

    async def _handler(self, ws: WebSocketServerProtocol):
        self._clients.add(ws)
        try:
            state = self._node.get_state()
            await ws.send(json.dumps(state))

            async for raw in ws:
                try:
                    reply = await self._node.dispatch(raw)
                    if reply:
                        await ws.send(reply)
                except Exception as e:
                    self._node.get_logger().error(
                        f"WebSocket handler exception for message '{raw[:100]}': {e}")
                    try:
                        await ws.send(json.dumps({"op": "error", "message": str(e)}))
                    except Exception:
                        pass
        except Exception as e:
            self._node.get_logger().error(f"WebSocket connection error: {e}")
        finally:
            self._clients.discard(ws)

    async def _state_broadcast_loop(self):
        while True:
            await asyncio.sleep(0.05)
            state = json.dumps(self._node.get_state())
            if self._clients:
                await asyncio.gather(
                    *(client.send(state) for client in self._clients),
                    return_exceptions=True,
                )

    async def run(self):
        self._node.get_logger().info(f"WebSocket server starting on port {self._port}")
        async with websockets.serve(self._handler, "0.0.0.0", self._port):
            await self._state_broadcast_loop()


# ==================== entry point ====================

def ros_spin_thread(node: Node):
    """Spin rclpy in a background thread so asyncio owns the main thread."""
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except rclpy.executors.ExternalShutdownException:
        pass


def main():
    rclpy.init()

    node = GuiServerNode()
    node.get_logger().info(f"gui_server starting on port {node.port}")

    # spin ROS2 in background
    spin_thread = threading.Thread(
        target=ros_spin_thread, args=(node,), daemon=True
    )
    spin_thread.start()

    # run asyncio websocket in main thread
    server = GuiWebSocketServer(node, node.port)
    try:
        asyncio.run(server.run())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        spin_thread.join(timeout=2)
