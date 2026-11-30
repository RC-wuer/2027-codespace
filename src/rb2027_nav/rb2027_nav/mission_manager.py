"""BR 自动比赛编排。

流程（规则 3.2.2 / 3.2.3 / 4.3.2）：
  启动区(地面) -> 坡道 -> 上坡 -> 传递区 -> 进 L1 -> 在 L1/L2 反复取方块、建塔

与机械解耦：到位后调用 Manipulate action，抓取/放置由另一节点实现。
与 TR 解耦：不发也不收任何 TR 信息（规则 11.11）。
"""

from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose
import tf2_ros

from rb2027_field.field_model import Field, rect_contains
from rb2027_interfaces.action import Climb, Dock, Manipulate
from rb2027_interfaces.msg import MissionState, LevelState, PauseState
from rb2027_interfaces.srv import SetLevel, SetPause, ResetMission, SetFootprint

from .progress import MissionProgress
from .util import yaw_of, wait_future


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self.declare_parameter("team", "red")
        self.declare_parameter("start_zone", "S1")
        self.declare_parameter("field_yaml", "")
        # safe：先用两个 L1 公共点满足保护法则（规则 3.6.1），再上 L2 加分
        self.declare_parameter("strategy", "safe")        # safe | l2 | l1_public | mixed
        self.declare_parameter("towers", 2)
        self.declare_parameter("blocks_per_tower", 3)
        self.declare_parameter("deadline_sec", 165.0)
        self.declare_parameter("do_final_goal", False)
        self.declare_parameter("progress_file", "~/.ros/rb2027_progress.json")
        self.declare_parameter("compact_half_length", 0.33)
        self.declare_parameter("compact_half_width", 0.33)
        self.declare_parameter("work_half_length", 0.60)
        self.declare_parameter("work_half_width", 0.45)
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")

        self.team = self.get_parameter("team").value
        self.field = Field.load(self.get_parameter("field_yaml").value or None)
        self.stations = self.field.stations(self.team, self.get_parameter("start_zone").value)
        self.public_sites = {
            s["id"] for s in self.field.cfg["build_sites"]["list"]
            if s.get("owner") == "public"
        }
        self.level = "ground"
        self.level_ready = threading.Event()

        self.stop_event = threading.Event()
        self.pause_event = threading.Event()
        self.pause_reason = ""
        self.worker = None
        self.t0 = None

        # 建塔进度（"过点"记忆）：reset 默认保留，只有 restart 才清
        self.blocks = int(self.get_parameter("blocks_per_tower").value)
        self.progress = MissionProgress(
            self.blocks, self.get_parameter("progress_file").value)
        self.progress.load()
        self.sites = self.targets()[: int(self.get_parameter("towers").value)]
        self.total_steps = len(self.sites) * self.blocks
        self.step = self.progress.total(self.sites)

        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, self.get_parameter("cmd_topic").value, 10)

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=self.cb)
        self.climb = ActionClient(self, Climb, "/rb2027/climb_ramp", callback_group=self.cb)
        self.dock = ActionClient(self, Dock, "/rb2027/dock", callback_group=self.cb)
        self.manip = ActionClient(self, Manipulate, "/manip/execute", callback_group=self.cb)
        self.level_cli = self.create_client(SetLevel, "/rb2027/set_level", callback_group=self.cb)
        self.pause_cli = self.create_client(SetPause, "/rb2027/set_pause", callback_group=self.cb)
        self.footprint_cli = self.create_client(
            SetFootprint, "/rb2027/set_footprint", callback_group=self.cb)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)

        self.state_pub = self.create_publisher(MissionState, "/rb2027/mission/state", 10)
        self.create_subscription(LevelState, "/rb2027/level", self.on_level, 10)
        self.create_subscription(PauseState, "/rb2027/pause_state", self.on_pause_state, 10)
        self.create_service(Trigger, "/rb2027/mission/start", self.on_start)
        self.create_service(Trigger, "/rb2027/mission/stop", self.on_stop)
        self.create_service(ResetMission, "/rb2027/mission/reset", self.on_reset)
        self.create_service(Trigger, "/rb2027/mission/end", self.on_end)
        self.create_timer(0.2, self.publish_state)
        self.get_logger().info(f"mission_manager: team={self.team} strategy={self.get_parameter('strategy').value}")

    # ------------------------------------------------------------------
    # 基础
    # ------------------------------------------------------------------
    def on_level(self, msg: LevelState):
        if not msg.confirmed:
            return
        self.level = msg.level
        self.level_ready.set()

    def on_pause_state(self, msg: PauseState):
        """规则 11.4：暂停只停作动器，任务状态保留；恢复后从当前步骤继续。"""
        if msg.paused and not self.pause_event.is_set():
            self.pause_event.set()
            self.pause_reason = msg.reason or "manual"
            self.get_logger().warn(f"任务暂停：{self.pause_reason}（恢复后继续当前步骤）")
        elif not msg.paused and self.pause_event.is_set():
            self.pause_event.clear()
            self.pause_reason = ""
            self.get_logger().info("暂停解除，继续当前步骤")

    def _start_worker(self) -> bool:
        if self.worker and self.worker.is_alive():
            return False
        self.stop_event.clear()
        self.t0 = time.monotonic()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()
        return True

    def on_start(self, req, res):
        if not self._start_worker():
            res.success = False
            res.message = "mission already running"
            return res
        res.success = True
        res.message = ("started" if self.level == "ground"
                       else f"resume on {self.level}, completed={self.step}/{self.total_steps}")
        return res

    def on_stop(self, req, res):
        self.stop_event.set()
        self.publish_state()
        res.success = True
        res.message = "stopping"
        return res

    def on_end(self, req, res):
        """比赛结束哨声（规则 4.6.1）：立即停，不再执行任何动作。"""
        self.stop_event.set()
        self.stop_robot()
        self.set_state("ENDED", "比赛结束")
        self.publish_state()
        res.success = True
        res.message = "ended"
        return res

    def on_reset(self, req: ResetMission.Request, res: ResetMission.Response):
        """重试/重置入口（规则 5.3.1/5.3.2/5.3.3）。

        机器人由队员搬到位之后再调用；本服务只复位导航状态、重定位与进度。
        """
        zone = (req.zone or "").strip()
        if zone not in ("start", "l1_retry"):
            res.success = False
            res.message = "zone 必须是 start 或 l1_retry"
            return res
        if zone == "l1_retry" and not self.progress.entered_l1:
            res.success = False
            res.message = "BR 尚未完整进入过 L1，不能用 L1 重试区（规则 5.3.1）"
            return res
        self.get_logger().warn(
            f"重置：zone={zone} keep_progress={req.keep_progress} hold={req.hold_sec}")

        # 1) 停掉当前任务线程（会取消正在跑的动作）
        self.stop_event.set()
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=12.0)
        if self.worker and self.worker.is_alive():
            res.success = False
            res.message = "旧任务仍未退出，稍后重试"
            return res
        self.worker = None
        self.stop_event.clear()

        # 2) 进度
        if not req.keep_progress:
            self.progress.clear()
        self.progress.save()

        # 3) 复位位姿与层级
        if zone == "start":
            x, y, yaw = self.stations["start"]
            level = "ground"
            if self.level != "ground":
                self.get_logger().warn(
                    "BR 回到地面启动区只允许发生在重试流程（规则 4.3.2 / 5.3.1）")
        else:
            r = self.field.team(self.team)["l1_retry"]["rect"]
            x = (min(r[0], r[2]) + max(r[0], r[2])) / 2.0
            y = (min(r[1], r[3]) + max(r[1], r[3])) / 2.0
            yaw = 0.0
            level = "l1"
        self._publish_initial_pose(x, y, yaw)
        self._set_level_raw(level)

        # 4) 状态
        self.step = self.progress.total(self.sites)
        self.t0 = None
        self.set_state("IDLE", f"reset -> {zone}")
        self.publish_state()

        # 5) 强制重试最短停留（规则 5.3.3）
        if float(req.hold_sec) > 0.0:
            self._set_pause(True, "forced_retry", float(req.hold_sec))

        # 6) 可选：立刻继续
        if bool(req.auto_start):
            self._start_worker()

        res.success = True
        res.message = f"reset to {zone}, completed={self.step}/{self.total_steps}"
        res.completed = int(self.step)
        return res

    # ------------------------------------------------------------------
    # 重置辅助
    # ------------------------------------------------------------------
    def _publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.get_parameter("map_frame").value
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance = [0.0] * 36
        msg.pose.covariance[0] = 0.0025
        msg.pose.covariance[7] = 0.0025
        msg.pose.covariance[35] = 0.01
        self.initial_pose_pub.publish(msg)

    def _set_pause(self, paused: bool, reason: str, hold_sec: float) -> bool:
        if not self.pause_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("pause_manager 不可用")
            return False
        req = SetPause.Request()
        req.paused = bool(paused)
        req.reason = reason
        req.hold_sec = float(hold_sec)
        fut = self.pause_cli.call_async(req)
        if not wait_future(fut, 3.0):
            return False
        return bool(fut.result().success)

    def set_state(self, state: str, detail: str = ""):
        self.state = state
        self.detail = detail
        self.get_logger().info(f"[mission] {state} {detail}")

    def publish_state(self):
        msg = MissionState()
        msg.state = getattr(self, "state", "IDLE")
        msg.detail = getattr(self, "detail", "")
        msg.level = self.level
        msg.step = self.step
        msg.total_steps = self.total_steps
        msg.elapsed_sec = float(time.monotonic() - self.t0) if self.t0 else 0.0
        msg.paused = bool(self.pause_event.is_set())
        self.state_pub.publish(msg)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value,
                self.get_parameter("base_frame").value, Time())
            p = t.transform.translation
            return p.x, p.y, yaw_of(t.transform.rotation)
        except Exception:
            return None

    def stop_robot(self):
        z = Twist()
        for _ in range(5):
            self.cmd_pub.publish(z)
            time.sleep(0.02)

    def deadline_hit(self) -> bool:
        d = float(self.get_parameter("deadline_sec").value)
        return self.t0 is not None and (time.monotonic() - self.t0) > d

    def interrupted(self) -> bool:
        return self.stop_event.is_set() or not rclpy.ok()

    def _wait_resume(self) -> bool:
        """阻塞到解除暂停。返回 False = 期间收到 stop / 节点关闭。"""
        announced = False
        while self.pause_event.is_set():
            if self.stop_event.is_set() or not rclpy.ok():
                return False
            if not announced:
                self.get_logger().warn("等待裁判/操作员恢复…")
                announced = True
            time.sleep(0.05)
        return True

    # ------------------------------------------------------------------
    # Action 封装
    # ------------------------------------------------------------------
    def _run_action(self, client, goal, timeout, feedback_cb=None,
                    pause_policy: str = "restart") -> tuple[bool, str]:
        """执行 action，并且可被暂停打断后原样重发。

        pause_policy:
          restart —— 暂停时取消 goal，恢复后重发同一个 goal（导航类，可重入）
          ignore  —— 不取消，只延长超时（Manipulate；机械节点自己监听暂停并冻结）
        """
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            if self.interrupted():
                return False, "stopped"
            # 暂停中不发起新动作
            if self.pause_event.is_set():
                t0 = time.monotonic()
                if not self._wait_resume():
                    return False, "stopped"
                deadline += time.monotonic() - t0
                continue

            if not client.wait_for_server(timeout_sec=5.0):
                return False, "server unavailable"
            # 重发前刷新位姿时间戳，否则暂停久于 TF 缓存会导致 Nav2 外推失败
            try:
                goal.pose.header.stamp = self.get_clock().now().to_msg()
            except AttributeError:
                pass
            fut = client.send_goal_async(goal, feedback_callback=feedback_cb)
            if not wait_future(fut, 5.0, self.stop_event):
                return False, "send timeout"
            gh = fut.result().goal_handle if fut.result() else None
            if gh is None or not gh.accepted:
                return False, "rejected"

            rf = gh.get_result_async()
            paused_since = None
            paused_during = False
            while not rf.done():
                if self.interrupted():
                    gh.cancel_goal_async()
                    return False, "stopped"
                if self.pause_event.is_set():
                    if paused_since is None:
                        paused_since = time.monotonic()
                    if pause_policy == "restart":
                        gh.cancel_goal_async()
                        paused_during = True
                        break
                elif paused_since is not None:
                    # 暂停结束但动作还在跑（ignore 策略）：把暂停时长补回超时
                    deadline += time.monotonic() - paused_since
                    paused_since = None
                if time.monotonic() > deadline:
                    gh.cancel_goal_async()
                    return False, "timeout"
                time.sleep(0.02)

            if paused_during:
                # 等旧 goal 真正收尾，再等恢复，然后重发
                wait_future(rf, 2.0, self.stop_event)
                t0 = time.monotonic()
                if not self._wait_resume():
                    return False, "stopped"
                deadline += time.monotonic() - t0
                continue

            r = rf.result()
            if r is None:
                return False, "no result"
            if r.status != 4:
                return False, f"status={r.status}"
            # NavigateToPose 的 result 是空消息，没有 success 字段
            ok = bool(getattr(r.result, "success", True))
            return ok, getattr(r.result, "message", "")
        return False, "shutdown"

    def nav_to(self, x, y, yaw, timeout=35.0) -> bool:
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.get_parameter("map_frame").value
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = x
        g.pose.pose.position.y = y
        g.pose.pose.orientation.z = math.sin(yaw / 2.0)
        g.pose.pose.orientation.w = math.cos(yaw / 2.0)
        ok, msg = self._run_action(self.nav, g, timeout)
        if not ok:
            self.get_logger().warn(f"nav_to({x:.2f},{y:.2f}) 失败: {msg}")
        return ok

    def climb_segment(self, start, end, rise, speed=0.30, timeout=25.0) -> bool:
        g = Climb.Goal()
        g.direction = "up" if rise >= 0 else "down"
        g.start_x, g.start_y = float(start[0]), float(start[1])
        g.end_x, g.end_y = float(end[0]), float(end[1])
        g.yaw = math.atan2(end[1] - start[1], end[0] - start[0])
        g.speed = speed
        g.rise = rise
        g.timeout_sec = timeout
        ok, msg = self._run_action(self.climb, g, timeout + 5.0)
        if not ok:
            self.get_logger().warn(f"climb {start}->{end} 失败: {msg}")
        return ok

    def dock_to(self, x, y, yaw, use_nav2=True, timeout=30.0) -> bool:
        g = Dock.Goal()
        g.x, g.y, g.yaw = float(x), float(y), float(yaw)
        g.tol_xy = 0.02
        g.tol_yaw = 0.03
        g.use_nav2 = use_nav2
        g.pre_dock_distance = 0.35
        g.timeout_sec = timeout
        ok, msg = self._run_action(self.dock, g, timeout + 5.0)
        if not ok:
            self.get_logger().warn(f"dock({x:.2f},{y:.2f}) 失败: {msg}")
        return ok

    def manipulate(self, kind: str, station: str, pose, level: int,
                   timeout=25.0, item: str = "any", target_z: float = 0.0) -> bool:
        g = Manipulate.Goal()
        g.kind = kind
        g.item = item
        g.station = station
        g.x, g.y, g.yaw = float(pose[0]), float(pose[1]), float(pose[2])
        g.level = level
        g.target_z = float(target_z)
        g.timeout_sec = timeout
        if not self._wait_resume():
            return False
        if not self.manip.wait_for_server(timeout_sec=2.0):
            # 机械节点缺失必须算失败：否则会"空跑"并把进度记成已完成，
            # 重启后按 5.3.2 恢复，永远不会补建。
            self.get_logger().error("机械节点未就绪，动作失败（不计进度）")
            return False

        # 作业时外廓展开（规则 11.7），围栏判定同步放大；结束恢复收起尺寸
        work = kind == "place"
        if work:
            self._set_footprint(
                float(self.get_parameter("work_half_length").value),
                float(self.get_parameter("work_half_width").value))
        try:
            # 机械动作不可重入：暂停时不取消，等它自己按 /rb2027/pause_state 冻结
            ok, msg = self._run_action(
                self.manip, g, timeout + 5.0, pause_policy="ignore")
        finally:
            if work:
                self._set_footprint(
                    float(self.get_parameter("compact_half_length").value),
                    float(self.get_parameter("compact_half_width").value))
        if not ok:
            self.get_logger().warn(f"manipulate {kind}@{station} 失败: {msg}")
        return ok

    def _set_footprint(self, half_length: float, half_width: float) -> None:
        if not self.footprint_cli.wait_for_service(timeout_sec=0.5):
            return
        req = SetFootprint.Request()
        req.half_length = float(half_length)
        req.half_width = float(half_width)
        self.footprint_cli.call_async(req)

    def _set_level_raw(self, level: str, timeout=8.0) -> bool:
        """不等待暂停解除的版本：重试复位期间也必须能切图。"""
        if not self.level_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("set_level 服务不可用")
            return False
        req = SetLevel.Request()
        req.level = level
        fut = self.level_cli.call_async(req)
        if not wait_future(fut, timeout, self.stop_event):
            return False
        ok = bool(fut.result().success)
        if ok:
            self.level = level
        return ok

    def set_level(self, level: str, timeout=8.0) -> bool:
        if not self._wait_resume():
            return False
        return self._set_level_raw(level, timeout)

    # ------------------------------------------------------------------
    # 站点逻辑
    # ------------------------------------------------------------------
    def targets(self) -> list[str]:
        strategy = self.get_parameter("strategy").value
        if strategy == "l1_public":
            return ["L1_PUB_N", "L1_PUB_S"]
        if strategy == "mixed":
            return ["L1_PUB_N", "L2_NW"]
        if strategy == "l2":
            # 离西侧传递区最近的两个 L2 建塔处（红队）
            return ["L2_NW", "L2_SW"] if self.team == "red" else ["L2_NE", "L2_SE"]
        # safe（默认）：先南后北两个 L1 公共点，最快满足保护法则拿五色石资格
        return ["L1_PUB_S", "L1_PUB_N", "L2_NW", "L2_SW"] \
            if self.team == "red" else ["L1_PUB_S", "L1_PUB_N", "L2_NE", "L2_SE"]

    def nearest_access(self):
        p = self.pose() or self.stations["transfer_dock"]
        best, best_d = None, 1e9
        for a in self.field.cfg["l2_access"]["points"]:
            d = math.hypot(a["center"][0] - p[0], a["center"][1] - p[1])
            if d < best_d:
                best, best_d = a["id"], d
        return self.field.l2_access(best)

    def goto_transfer(self) -> bool:
        """从任意层回到传递区。L2 要先下台阶。"""
        if self.level == "l2":
            acc = self.nearest_access()
            if not self.nav_to(acc["inside"][0], acc["inside"][1], acc["inward_yaw"]):
                return False
            if not self.climb_segment(acc["inside"], acc["outside"], -acc["step"],
                                      speed=0.18, timeout=12.0):
                return False
            if not self.set_level("l1"):
                return False
        return self.dock_to(*self.stations["transfer_dock"], use_nav2=True, timeout=25.0)

    def goto_site(self, site_id: str) -> bool:
        site = self.field.build_site(site_id)
        ax, ay, ayaw = self.field.approach(site)
        want = site["level"]

        if want == "l2" and self.level != "l2":
            acc = self.nearest_access()
            if not self.nav_to(acc["outside"][0], acc["outside"][1], acc["outward_yaw"]):
                return False
            if not self.climb_segment(acc["outside"], acc["inside"], acc["step"], speed=0.18, timeout=12.0):
                return False
            if not self.set_level("l2"):
                return False

        if want == "l1" and self.level == "l2":
            acc = self.nearest_access()
            if not self.nav_to(acc["inside"][0], acc["inside"][1], acc["inward_yaw"]):
                return False
            if not self.climb_segment(acc["inside"], acc["outside"], -acc["step"], speed=0.18, timeout=12.0):
                return False
            if not self.set_level("l1"):
                return False

        return self.dock_to(ax, ay, ayaw, use_nav2=True, timeout=30.0)

    # ------------------------------------------------------------------
    # 主流程
    # ------------------------------------------------------------------
    def bootstrap(self):
        """启动区 700x700，车贴着围栏，Nav2 会判"起点碰撞"。

        先沿对角直线挪 0.45 m 离开围栏，不经过规划器。
        """
        p = self.pose()
        if p is None:
            time.sleep(0.5)
            p = self.pose()
        if p is None:
            return
        x, y, _ = p
        d = 0.45
        toward_center = -1.0 if x < 0 else 1.0
        end = (x + toward_center * d * 0.32, y + d * 0.95)
        if not self.climb_segment((x, y), end, 0.0, speed=0.20, timeout=8.0):
            self.get_logger().warn("bootstrap 未完成，继续尝试导航")

    @staticmethod
    def _item_for(index: int) -> str:
        """规则 8.1.6b：必须 塔基 -> 中段 -> 塔顶。"""
        return ("base", "mid", "top")[max(0, min(2, index))]

    def _fully_in_l2(self, margin: float = 0.33) -> bool:
        """规则 3.5.4：往 L2 的塔上放塔顶时，BR 必须完全在 L2 区内。"""
        p = self.pose()
        if p is None:
            return False
        return rect_contains(self.field.l2_rect(), p[0], p[1], -abs(margin))

    def _protection_satisfied(self) -> bool:
        """规则 3.6.1 / 3.6.2：两座全塔且一座在公共区；满足后永久有效。"""
        ok = self.progress.protection_satisfied(self.sites, self.public_sites)
        if ok:
            self.progress.save()
        return ok

    def run(self):
        try:
            self.state = "IDLE"
            self.level_ready.wait(timeout=3.0)

            if self.level in ("l1", "l2"):
                # 重试后从 L1 重试区直接续跑，不再重新爬坡
                self.progress.entered_l1 = True
                self.progress.save()
                self.set_state("SERVE", f"从 {self.level} 继续（重试后续跑）")
            else:
                self.set_state("GROUND_TO_RAMP", "离开启动区")
                self.bootstrap()
                if not self.level_ready.wait(timeout=10.0):
                    self.get_logger().warn("未收到层级状态，按 ground 继续")
                if not self.nav_to(*self.stations["ramp_stage"], timeout=40.0):
                    raise RuntimeError("到坡道失败")
                if self.interrupted() or self.deadline_hit():
                    return

                self.set_state("CLIMB_UP", "上坡")
                if not self.climb_segment(self.stations["ramp_bottom"],
                                          self.stations["ramp_top"],
                                          rise=0.60, speed=0.30, timeout=25.0):
                    raise RuntimeError("上坡失败")
                if not self.set_level("l1"):
                    raise RuntimeError("切 L1 失败")

                self.set_state("ENTER_L1", "进入 L1")
                if not self.nav_to(*self.stations["l1_gate"], timeout=25.0):
                    raise RuntimeError("进 L1 失败")
                # 规则 5.3.1：完整进入过 L1 之后才能使用 L1 重试区
                self.progress.entered_l1 = True
                self.progress.save()

            self.set_state("SERVE", "取放循环")
            for site_id in self.sites:
                while not self.progress.is_done(site_id):
                    if self.interrupted():
                        return
                    if self.deadline_hit():
                        self.set_state("ENDED", "到点")
                        return
                    done = self.progress.count(site_id)
                    need = self._item_for(done)
                    self.set_state("SERVE", f"{site_id} {need} {done + 1}/{self.blocks}")

                    if not self.goto_transfer():
                        raise RuntimeError("传递区对接失败")
                    if not self.manipulate("pick", "TRANSFER",
                                           self.stations["transfer_dock"], 1,
                                           item=need):
                        raise RuntimeError("取方块失败")
                    if not self.goto_site(site_id):
                        raise RuntimeError(f"到 {site_id} 失败")

                    site = self.field.build_site(site_id)
                    if site["level"] == "l2" and not self._fully_in_l2():
                        raise RuntimeError("放置前未完全进入 L2（规则 3.5.4）")
                    # 放置面高度：塔基/中段/塔顶 = 层高 + 0 / 0.35 / 0.70
                    target_z = self.field.level_z(site["level"]) + 0.35 * done
                    if not self.manipulate("place", site_id,
                                           self.field.approach(site),
                                           {"l1": 1, "l2": 2}.get(site["level"], 1),
                                           item=need, target_z=target_z):
                        raise RuntimeError(f"{site_id} 放置失败")

                    # 过点：放置成功才算完成，不是"经过"就算
                    self.progress.mark(site_id)
                    self.progress.save()
                    self.step = self.progress.total(self.sites)

            if bool(self.get_parameter("do_final_goal").value) and not self.interrupted():
                if not self._protection_satisfied():
                    self.get_logger().warn(
                        "保护法则未满足（规则 3.6.1/4.5.1），禁止取五色石")
                else:
                    self.set_state("FINAL", "五色石")
                    if self.goto_transfer():
                        # 规则 3.4.5 / 6.3：五色石必须由 TR 直接交给 BR，不得触地
                        self.manipulate("receive_ball", "BALL",
                                        self.stations["transfer_dock"], 1,
                                        item="ball")
                        if self.goto_site("L2_NW"):   # 先上 L2
                            # 中央基座在 (0,0)，从南侧 0.55 m 处接近，避免撞立柱
                            self.dock_to(0.0, -0.55, math.pi / 2.0,
                                         use_nav2=True, timeout=20.0)
                            if self._fully_in_l2():
                                cb = self.field.cfg.get("central_base", {})
                                z = self.field.level_z("l2") + float(cb.get("height", 0.80))
                                self.manipulate("place", "CENTRAL_BASE",
                                                (0.0, 0.0, 0.0), 2,
                                                item="ball", target_z=z)
                            else:
                                self.get_logger().error(
                                    "放五色石前未完全进入 L2（规则 3.4.5/3.6.4）")

            self.set_state("DONE", "结束")
        except Exception as exc:                      # noqa: BLE001
            if self.stop_event.is_set():
                self.set_state("STOPPED", "操作员中止")
            else:
                self.set_state("FAULT", str(exc))
                self.get_logger().error(f"任务失败: {exc}")
        finally:
            self.stop_robot()


def main():
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = MissionManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
