#!/usr/bin/python3
"""Hold-to-drive PyQt5 controller for the ROBOCON mecanum chassis.

界面分四块：
  1. 速度设置     —— 三轴速度滑块 + 精确值 + 三档预设
  2. 运动控制     —— 八方向方向盘（含斜向）+ 原地旋转，按住才动
  3. 场地位置     —— 点卡片把小车传送到该落点（红/蓝出生点、黄色区、L1 高台）
  4. 状态与安全   —— 实时位姿、当前指令、停止/归零

安全约定（沿用原实现）：
  * 只有按住方向/旋转按钮或 WASD/QE 键时才发布 /cmd_vel，松开立即发一次零速并停发。
  * 窗口失焦、Esc、空格都会立刻停车。
"""

from dataclasses import dataclass
import math
import signal
import subprocess
import sys
import time

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from PyQt5.QtCore import QEvent
from PyQt5.QtCore import QTimer
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy.node import Node


@dataclass(frozen=True)
class SpeedSpec:
    key: str
    label: str
    unit: str
    minimum: float
    maximum: float
    initial: float


@dataclass(frozen=True)
class SpawnPoint:
    """场地上的一个落点（世界坐标系）。"""

    key: str
    label: str
    detail: str
    x: float
    y: float
    z: float
    yaw: float


FORWARD = 'forward'
LATERAL = 'lateral'
ROTATION = 'rotation'
SLIDER_STEPS = 1000
INV_SQRT2 = 1.0 / math.sqrt(2.0)

# 场地 11x11 m（±5.5），红方 y>0、蓝方 y<0；中央隔板位于 y=0。
# L1 高台台面 z=0.6，机器人中心默认离地 0.15 m。
SPAWN_POINTS = (
    SpawnPoint('red_home', '红方出生点', 'x -5.10 · y +4.40',
               -5.10, 4.40, 0.15, 0.0),
    SpawnPoint('blue_home', '蓝方出生点', 'x -5.10 · y -4.40',
               -5.10, -4.40, 0.15, 0.0),
    SpawnPoint('field_center', '场地中心', 'x 0.00 · y 0.00',
               0.0, 0.0, 0.25, 0.0),
    SpawnPoint('yellow_red', '黄色区 · 红方', 'x -4.25 · y +0.35',
               -4.25, 0.35, 0.15, 0.0),
    SpawnPoint('yellow_blue', '黄色区 · 蓝方', 'x -4.25 · y -0.35',
               -4.25, -0.35, 0.15, 0.0),
    SpawnPoint('l1_red', 'L1 高台 · 红方', 'x -1.30 · y +3.50 · z 0.60',
               -1.30, 3.50, 0.75, 0.0),
)

# 方向盘按钮：(vx, vy, wz) 单位向量。斜向同时给两个分量，发布时按 1/√2 归一化。
MOTION_VECTORS = (
    ('↖', '左前', (1.0, 1.0, 0.0)),
    ('↑', '前进', (1.0, 0.0, 0.0)),
    ('↗', '右前', (1.0, -1.0, 0.0)),
    ('←', '左移', (0.0, 1.0, 0.0)),
    ('→', '右移', (0.0, -1.0, 0.0)),
    ('↙', '左后', (-1.0, 1.0, 0.0)),
    ('↓', '后退', (-1.0, 0.0, 0.0)),
    ('↘', '右后', (-1.0, -1.0, 0.0)),
)

SPEED_PRESETS = (
    ('慢速 40%', 0.40),
    ('标准 100%', 1.00),
    ('高速 全部上限', None),
)

KEY_VECTORS = {
    Qt.Key_W: (1.0, 0.0, 0.0),
    Qt.Key_S: (-1.0, 0.0, 0.0),
    Qt.Key_A: (0.0, 1.0, 0.0),
    Qt.Key_D: (0.0, -1.0, 0.0),
    Qt.Key_Q: (0.0, 0.0, 1.0),
    Qt.Key_E: (0.0, 0.0, -1.0),
}

CARD_STYLE = """
QPushButton#spawnCard {
    background: #ffffff; border: 1px solid #d8dde3; border-radius: 8px;
    padding: 9px 12px; text-align: left; color: #2b333c;
}
QPushButton#spawnCard:hover { background: #f1f5f9; border-color: #b9c3cd; }
QPushButton#spawnCard:checked {
    background: #fdf3e0; border: 2px solid #d89b35; color: #5a4318;
}
"""


def _read_pose(entity, timeout=6.0):
    """读取模型位姿，返回 (x, y, z, yaw) 或 None（读不到/实体不存在）。"""
    try:
        result = subprocess.run(
            ['gz', 'model', '-m', entity, '-p'],
            capture_output=True, text=True, timeout=timeout)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return None
    numbers = []
    for token in result.stdout.split():
        try:
            numbers.append(float(token))
        except ValueError:
            return None
    if len(numbers) < 6:
        return None
    return numbers[0], numbers[1], numbers[2], numbers[5]


def teleport_entity(entity, x, y, z, yaw, timeout=10.0, attempts=3):
    """用 gz 传输层设置模型位姿（不依赖 ROS 服务，Gazebo Classic 通用）。

    gz model 在 Gazebo 未运行时静默返回 0，所以必须回读位姿做闭环校验。
    返回 (成功, 说明文字)。
    """
    command = [
        'gz', 'model', '-m', entity,
        '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', f'{z:.3f}',
        '-Y', f'{yaw:.3f}',
    ]
    last_error = '未知原因'
    for _ in range(attempts):
        try:
            result = subprocess.run(
                command, capture_output=True, text=True, timeout=timeout)
        except FileNotFoundError:
            return False, '找不到 gz 命令（需要 Gazebo Classic）'
        except subprocess.TimeoutExpired:
            last_error = 'gz 命令超时，Gazebo 可能卡住'
            continue
        output = f'{result.stdout}\n{result.stderr}'.lower()
        if 'not running' in output:
            return False, 'Gazebo 未运行'

        pose = _read_pose(entity, timeout=timeout)
        if pose is None:
            last_error = f'Gazebo 中没有实体 {entity}'
            continue
        px, py, pz, pyaw = pose
        if abs(px - x) < 0.08 and abs(py - y) < 0.08:
            return True, f'已传送到 ({px:.2f}, {py:.2f}, {pz:.2f})'
        last_error = f'回读位姿未到位（{px:.2f}, {py:.2f}）'
    return False, last_error


def normalize_vector(vx, vy, wz):
    """把叠加后的方向向量夹到 [-1, 1]，斜向按 1/√2 归一化，避免速度超限。"""
    vx = max(-1.0, min(1.0, vx))
    vy = max(-1.0, min(1.0, vy))
    wz = max(-1.0, min(1.0, wz))
    if vx and vy:
        vx *= INV_SQRT2
        vy *= INV_SQRT2
    return vx, vy, wz


class ChassisGui(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.publisher = node.create_publisher(Twist, '/cmd_vel', 10)
        self.publish_rate = max(
            1.0, float(node.get_parameter('publish_rate').value)
        )
        linear_limit = max(
            0.05, float(node.get_parameter('linear_limit').value)
        )
        angular_limit = max(
            0.05, float(node.get_parameter('angular_limit').value)
        )
        self.entity_name = str(node.get_parameter('entity').value)
        self.specs = {
            FORWARD: SpeedSpec(
                FORWARD, '前后速度', 'm/s',
                0.05, linear_limit, 0.35,
            ),
            LATERAL: SpeedSpec(
                LATERAL, '横向速度', 'm/s',
                0.05, linear_limit, 0.30,
            ),
            ROTATION: SpeedSpec(
                ROTATION, '旋转速度', 'rad/s',
                0.10, angular_limit, 0.65,
            ),
        }
        self.sliders = {}
        self.spinboxes = {}
        self.direction_buttons = {}
        self.cards = {}
        # 按压计数：同一个方向可能被表格按钮与方向盘按钮同时按住，
        # 用计数避免松开其中一个就误停。
        self.held = {}
        self.selected_spawn = None
        self.pose_text = '等待 /gazebo/model_states…'
        self.teleport_text = '尚未传送'
        self.pose_from_ros = False
        self.started_at = time.monotonic()
        self.closing = False

        self.setWindowTitle('RC2027 麦克纳姆底盘按住控制')
        self.setMinimumWidth(1000)
        self._build_ui()

        self.spin_timer = QTimer(self)
        self.spin_timer.timeout.connect(self._spin_ros)
        self.spin_timer.start(20)

        self.publish_timer = QTimer(self)
        self.publish_timer.timeout.connect(self._publish_active_command)
        self.publish_interval_ms = max(
            1, round(1000.0 / self.publish_rate)
        )

        self.pose_timer = QTimer(self)
        self.pose_timer.timeout.connect(self._refresh_badges)
        self.pose_timer.start(500)

        self.subscription = node.create_subscription(
            ModelStates, '/gazebo/model_states', self._on_model_states, 10)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(13)

        self._build_header(layout)
        self._build_badges(layout)
        self._build_speed_panel(layout)
        self._build_motion_panel(layout)
        self._build_position_panel(layout)

        stop_button = QPushButton('停止 / 全部归零   （Esc 或 空格）')
        stop_button.setMinimumHeight(54)
        stop_button.setStyleSheet(
            'QPushButton { background: #b83232; color: white; '
            'border-radius: 7px; font-size: 15px; font-weight: 700; } '
            'QPushButton:hover { background: #982727; }'
        )
        stop_button.clicked.connect(self._stop_motion)
        layout.addWidget(stop_button)

        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.status_label.setStyleSheet(
            'QLabel { background: white; border: 1px solid #d8dde3; '
            'border-radius: 6px; padding: 10px; color: #37424d; }'
        )
        layout.addWidget(self.status_label)
        self._update_idle_status()

        self.setCentralWidget(root)

    def _build_header(self, layout):
        title = QLabel('麦克纳姆底盘按住控制')
        title_font = QFont()
        title_font.setPointSize(18)
        title_font.setBold(True)
        title.setFont(title_font)
        layout.addWidget(title)

        subtitle = QLabel(
            '按住方向按钮 / WASD 才发布速度，松开立即停车，空闲时不发送 /cmd_vel。'
            '斜向按钮会同时给前后与横向分量（按 1/√2 归一化）。'
        )
        subtitle.setWordWrap(True)
        subtitle.setStyleSheet('color: #59636f;')
        layout.addWidget(subtitle)

    def _build_badges(self, layout):
        row = QHBoxLayout()
        row.setSpacing(9)
        self.badge_freq = self._make_badge(
            f'指令频率 {self.publish_rate:.0f} Hz', '#eef3f8', '#325168')
        self.badge_pose = self._make_badge('位姿读取中…', '#eef7ee', '#2d5a33')
        self.badge_cmd = self._make_badge('当前指令 vx 0.00 · vy 0.00 · wz 0.00',
                                          '#f7f2e8', '#5a4318')
        self.badge_link = self._make_badge('传送：尚未传送', '#f4f0f8', '#4a3760')
        for badge in (self.badge_freq, self.badge_pose,
                      self.badge_cmd, self.badge_link):
            row.addWidget(badge, 1)
        layout.addLayout(row)

    def _make_badge(self, text, background, colour):
        label = QLabel(text)
        label.setStyleSheet(
            f'QLabel {{ background: {background}; color: {colour}; '
            'border-radius: 6px; padding: 7px 10px; font-size: 12px; }'
        )
        label.setAlignment(Qt.AlignCenter)
        return label

    def _build_speed_panel(self, layout):
        header = QHBoxLayout()
        header.setSpacing(8)
        title = QLabel('速度设置')
        title.setStyleSheet('font-weight: 700; color: #2b333c; font-size: 14px;')
        header.addWidget(title)
        header.addStretch(1)
        for text, factor in SPEED_PRESETS:
            button = QPushButton(text)
            button.setMinimumHeight(30)
            button.setCursor(Qt.PointingHandCursor)
            button.setStyleSheet(
                'QPushButton { background: #eef2f6; border: 1px solid #d3dae1; '
                'border-radius: 6px; padding: 4px 12px; color: #35414c; } '
                'QPushButton:hover { background: #e2e9f0; }'
            )
            button.clicked.connect(
                lambda _checked=False, f=factor: self._apply_preset(f))
            header.addWidget(button)
        layout.addLayout(header)

        panel = QFrame()
        panel.setFrameShape(QFrame.StyledPanel)
        panel.setStyleSheet(
            'QFrame { background: #f4f6f8; border: 1px solid #d8dde3; '
            'border-radius: 8px; }'
        )
        grid = QGridLayout(panel)
        grid.setContentsMargins(16, 14, 16, 14)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(12)

        headers = ('轴', '速度滑块', '精确值', '按住控制')
        for column, text in enumerate(headers):
            label = QLabel(text)
            label.setStyleSheet('font-weight: 600; color: #303841;')
            grid.addWidget(label, 0, column)

        button_rows = {
            FORWARD: (
                ('后退', (1.0, 0.0, 0.0)),
                ('前进', (-1.0, 0.0, 0.0)),
            ),
            LATERAL: (
                ('右移', (0.0, -1.0, 0.0)),
                ('左移', (0.0, 1.0, 0.0)),
            ),
            ROTATION: (
                ('右转', (0.0, 0.0, -1.0)),
                ('左转', (0.0, 0.0, 1.0)),
            ),
        }

        for row, spec in enumerate(self.specs.values(), start=1):
            name = QLabel(f'{spec.label}\n{spec.unit}')
            name.setMinimumWidth(96)
            grid.addWidget(name, row, 0)

            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, SLIDER_STEPS)
            slider.setSingleStep(1)
            slider.setPageStep(25)
            slider.setTickInterval(SLIDER_STEPS // 10)
            slider.setTickPosition(QSlider.TicksBelow)
            slider.setMinimumWidth(300)
            slider.setValue(self._speed_to_slider(spec, spec.initial))
            grid.addWidget(slider, row, 1)
            self.sliders[spec.key] = slider

            spinbox = QDoubleSpinBox()
            spinbox.setRange(spec.minimum, spec.maximum)
            spinbox.setSingleStep(0.05)
            spinbox.setDecimals(2)
            spinbox.setSuffix(f' {spec.unit}')
            spinbox.setValue(spec.initial)
            spinbox.setMinimumWidth(130)
            grid.addWidget(spinbox, row, 2)
            self.spinboxes[spec.key] = spinbox

            slider.valueChanged.connect(
                lambda value, axis=spec: self._slider_changed(axis, value)
            )
            spinbox.valueChanged.connect(
                lambda value, axis=spec: self._spinbox_changed(axis, value)
            )

            button_box = QGridLayout()
            button_box.setHorizontalSpacing(8)
            for column, (text, vector) in enumerate(button_rows[spec.key]):
                button = QPushButton(text)
                button.setMinimumHeight(42)
                button.setMinimumWidth(78)
                button.setToolTip('按住运动，松开立即停止')
                button.pressed.connect(
                    lambda v=vector: self._press_vector(v))
                button.released.connect(lambda v=vector: self._release_vector(v))
                button_box.addWidget(button, 0, column)
                self.direction_buttons[vector] = button
            grid.addLayout(button_box, row, 3)

        layout.addWidget(panel)

    def _build_motion_panel(self, layout):
        row = QHBoxLayout()
        row.setSpacing(12)

        pad_frame = QFrame()
        pad_frame.setStyleSheet(
            'QFrame { background: #f4f6f8; border: 1px solid #d8dde3; '
            'border-radius: 8px; }'
        )
        pad_box = QVBoxLayout(pad_frame)
        pad_box.setContentsMargins(14, 12, 14, 12)
        pad_box.setSpacing(8)
        pad_title = QLabel('八方向方向盘 · 按住移动')
        pad_title.setStyleSheet('font-weight: 700; color: #2b333c; border: none;')
        pad_box.addWidget(pad_title)

        pad = QGridLayout()
        pad.setSpacing(7)
        positions = {
            (1.0, 1.0, 0.0): (0, 0), (1.0, 0.0, 0.0): (0, 1),
            (1.0, -1.0, 0.0): (0, 2),
            (0.0, 1.0, 0.0): (1, 0),
            (0.0, -1.0, 0.0): (1, 2),
            (-1.0, 1.0, 0.0): (2, 0), (-1.0, 0.0, 0.0): (2, 1),
            (-1.0, -1.0, 0.0): (2, 2),
        }
        for glyph, tooltip, vector in MOTION_VECTORS:
            button = QPushButton(glyph)
            button.setToolTip(f'{tooltip}（按住运动）')
            button.setMinimumSize(70, 56)
            button.setCursor(Qt.PointingHandCursor)
            button.setStyleSheet(
                'QPushButton { background: #ffffff; border: 1px solid #cdd5dd; '
                'border-radius: 8px; font-size: 26px; font-weight: 700; '
                'color: #33414d; padding: 0px; } '
                'QPushButton:hover { background: #e8eff6; } '
                'QPushButton:pressed { background: #d89b35; color: #ffffff; }'
            )
            button.pressed.connect(lambda v=vector: self._press_vector(v))
            button.released.connect(lambda v=vector: self._release_vector(v))
            r, c = positions[vector]
            pad.addWidget(button, r, c)

        hub = QLabel('中\n心')
        hub.setAlignment(Qt.AlignCenter)
        hub.setMinimumSize(70, 52)
        hub.setStyleSheet(
            'QLabel { background: #e7ecf2; border: 1px dashed #bcc7d2; '
            'border-radius: 8px; color: #7b8794; font-size: 11px; }'
        )
        pad.addWidget(hub, 1, 1)
        pad_box.addLayout(pad)
        hint = QLabel('W/S 前后 · A/D 左右 · Q/E 旋转')
        hint.setStyleSheet('color: #6b7783; font-size: 11px; border: none;')
        pad_box.addWidget(hint)
        row.addWidget(pad_frame)

        spin_frame = QFrame()
        spin_frame.setStyleSheet(
            'QFrame { background: #f4f6f8; border: 1px solid #d8dde3; '
            'border-radius: 8px; }'
        )
        spin_box = QVBoxLayout(spin_frame)
        spin_box.setContentsMargins(14, 12, 14, 12)
        spin_box.setSpacing(9)
        spin_title = QLabel('原地旋转 · 按住转动')
        spin_title.setStyleSheet(
            'font-weight: 700; color: #2b333c; border: none;')
        spin_box.addWidget(spin_title)
        for text, vector in (('↺  左转', (0.0, 0.0, 1.0)),
                             ('↻  右转', (0.0, 0.0, -1.0))):
            button = QPushButton(text)
            button.setMinimumHeight(56)
            button.setCursor(Qt.PointingHandCursor)
            button.setStyleSheet(
                'QPushButton { background: #ffffff; border: 1px solid #cdd5dd; '
                'border-radius: 8px; font-size: 16px; font-weight: 700; '
                'color: #33414d; } '
                'QPushButton:hover { background: #e8eff6; } '
                'QPushButton:pressed { background: #d89b35; color: #ffffff; }'
            )
            button.pressed.connect(lambda v=vector: self._press_vector(v))
            button.released.connect(lambda v=vector: self._release_vector(v))
            spin_box.addWidget(button)
        hint = QLabel('松开即停，旋转速度沿用上面的设置。')
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #6b7783; font-size: 11px; border: none;')
        spin_box.addWidget(hint)
        row.addWidget(spin_frame, 1)
        layout.addLayout(row)

    def _build_position_panel(self, layout):
        panel = QFrame()
        panel.setFrameShape(QFrame.StyledPanel)
        panel.setStyleSheet(
            'QFrame { background: #f4f6f8; border: 1px solid #d8dde3; '
            'border-radius: 8px; }'
        )
        outer = QVBoxLayout(panel)
        outer.setContentsMargins(16, 13, 16, 13)
        outer.setSpacing(9)

        head = QHBoxLayout()
        title = QLabel('场地位置 · 点击卡片传送小车')
        title.setStyleSheet('font-weight: 700; color: #2b333c; border: none;')
        head.addWidget(title)
        head.addStretch(1)
        self.auto_teleport = QCheckBox('点击卡片立即传送')
        self.auto_teleport.setChecked(True)
        self.auto_teleport.setStyleSheet('border: none; color: #46525e;')
        head.addWidget(self.auto_teleport)
        outer.addLayout(head)

        grid = QGridLayout()
        grid.setSpacing(8)
        self.card_group = QButtonGroup(self)
        self.card_group.setExclusive(True)
        for index, spawn in enumerate(SPAWN_POINTS):
            card = QPushButton(
                f'{spawn.label}\n{spawn.detail}')
            card.setCheckable(True)
            card.setCursor(Qt.PointingHandCursor)
            card.setMinimumHeight(58)
            card.setObjectName('spawnCard')
            card.setStyleSheet(CARD_STYLE)
            card.clicked.connect(
                lambda _checked=False, s=spawn: self._card_clicked(s))
            grid.addWidget(card, index // 2, index % 2)
            self.card_group.addButton(card)
            self.cards[spawn.key] = card
        outer.addLayout(grid)

        custom = QHBoxLayout()
        custom.setSpacing(8)
        custom.addWidget(QLabel('自定义 x / y / 朝向'))
        self.custom_x = self._make_coordinate_box(-5.5, 5.5, 0.0)
        self.custom_y = self._make_coordinate_box(-5.5, 5.5, 0.0)
        self.custom_yaw = self._make_coordinate_box(-180.0, 180.0, 0.0)
        self.custom_yaw.setSuffix(' °')
        for widget in (self.custom_x, self.custom_y, self.custom_yaw):
            custom.addWidget(widget)
        teleport_button = QPushButton('传送到自定义坐标')
        teleport_button.setMinimumHeight(34)
        teleport_button.setCursor(Qt.PointingHandCursor)
        teleport_button.setStyleSheet(
            'QPushButton { background: #d89b35; color: #181818; '
            'border: none; border-radius: 6px; padding: 6px 14px; '
            'font-weight: 700; } '
            'QPushButton:hover { background: #c68a26; }'
        )
        teleport_button.clicked.connect(self._teleport_custom)
        custom.addWidget(teleport_button)
        custom.addStretch(1)
        outer.addLayout(custom)

        layout.addWidget(panel)

    def _make_coordinate_box(self, minimum, maximum, value):
        box = QDoubleSpinBox()
        box.setRange(minimum, maximum)
        box.setSingleStep(0.1)
        box.setDecimals(2)
        box.setValue(value)
        box.setMinimumWidth(104)
        return box

    # -------------------------------------------------------------- 速度换算
    def _speed_to_slider(self, spec, speed):
        bounded = min(max(speed, spec.minimum), spec.maximum)
        ratio = (bounded - spec.minimum) / (spec.maximum - spec.minimum)
        return round(ratio * SLIDER_STEPS)

    def _slider_to_speed(self, spec, value):
        ratio = value / SLIDER_STEPS
        return spec.minimum + ratio * (spec.maximum - spec.minimum)

    def _slider_changed(self, spec, value):
        spinbox = self.spinboxes[spec.key]
        spinbox.blockSignals(True)
        spinbox.setValue(self._slider_to_speed(spec, value))
        spinbox.blockSignals(False)
        self._refresh_status()

    def _spinbox_changed(self, spec, value):
        slider = self.sliders[spec.key]
        slider.blockSignals(True)
        slider.setValue(self._speed_to_slider(spec, value))
        slider.blockSignals(False)
        self._refresh_status()

    def _apply_preset(self, factor):
        for spec in self.specs.values():
            if factor is None:
                target = spec.maximum
            else:
                target = min(spec.maximum, spec.initial * factor)
            self.spinboxes[spec.key].setValue(target)
        label = '全部上限' if factor is None else f'{factor * 100:.0f}%'
        self.status_label.setText(f'已套用速度预设：{label}。')

    # ------------------------------------------------------------ 运动与发布
    def _press_vector(self, vector):
        if self.closing:
            return
        self.held[vector] = self.held.get(vector, 0) + 1
        self._publish_active_command()
        self.publish_timer.start(self.publish_interval_ms)
        self._refresh_status()

    def _release_vector(self, vector):
        count = self.held.get(vector, 0) - 1
        if count > 0:
            self.held[vector] = count
        else:
            self.held.pop(vector, None)
        self._sync_after_release()

    def _sync_after_release(self):
        if self.held:
            self._refresh_status()
            return
        self.publish_timer.stop()
        self._publish_twist(Twist())
        self._update_idle_status()
        self._refresh_badges()

    def _stop_motion(self):
        was_active = bool(self.held)
        self.held.clear()
        self.publish_timer.stop()
        if was_active:
            self._publish_twist(Twist())
        self._update_idle_status()
        self._refresh_badges()

    def _combined_command(self):
        vx = vy = wz = 0.0
        for vector in self.held:
            vx += vector[0]
            vy += vector[1]
            wz += vector[2]
        vx, vy, wz = normalize_vector(vx, vy, wz)
        forward = self.spinboxes[FORWARD].value() * vx
        lateral = self.spinboxes[LATERAL].value() * vy
        rotation = self.spinboxes[ROTATION].value() * wz
        return forward, lateral, rotation

    def _publish_active_command(self):
        if (not self.held or self.closing or self.node is None
                or not rclpy.ok()):
            return
        forward, lateral, rotation = self._combined_command()
        message = Twist()
        message.linear.x = forward
        message.linear.y = lateral
        message.angular.z = rotation
        self._publish_twist(message)
        self._refresh_status()

    def _publish_twist(self, message):
        if self.node is not None and rclpy.ok():
            self.publisher.publish(message)

    # ---------------------------------------------------------------- 传送
    def _card_clicked(self, spawn):
        self.selected_spawn = spawn
        if self.auto_teleport.isChecked():
            self._do_teleport(spawn.x, spawn.y, spawn.z, spawn.yaw,
                              f'{spawn.label}')
        else:
            self.teleport_text = f'已选中 {spawn.label}（未传送）'
            self.badge_link.setText(f'传送：{self.teleport_text}')

    def _teleport_custom(self):
        yaw = math.radians(self.custom_yaw.value())
        self._do_teleport(self.custom_x.value(), self.custom_y.value(),
                          0.15, yaw, '自定义坐标')

    def _do_teleport(self, x, y, z, yaw, label):
        self._stop_motion()
        ok, detail = teleport_entity(self.entity_name, x, y, z, yaw)
        if ok:
            self.teleport_text = f'{label} · {detail}'
            self.badge_link.setText(f'传送：{label} 完成')
            self.status_label.setText(
                f'已把 {self.entity_name} 传送到 {label}：'
                f'x={x:.2f} m, y={y:.2f} m, yaw={math.degrees(yaw):+.0f}°。'
            )
        else:
            self.teleport_text = f'{label} · 失败：{detail}'
            self.badge_link.setText(f'传送失败：{detail}')
            self.status_label.setText(
                f'传送 {label} 失败：{detail}。'
                f'确认 Gazebo 正在运行且实体名为 {self.entity_name}。'
            )

    # ---------------------------------------------------------------- 状态
    def _on_model_states(self, message):
        if self.closing:
            return
        names = list(message.name)
        if self.entity_name not in names:
            self.pose_text = f'{self.entity_name} 不在 Gazebo 中'
            return
        index = names.index(self.entity_name)
        pose = message.pose[index]
        yaw = math.degrees(_yaw_from_quaternion(pose.orientation))
        self.pose_text = (f'位姿 x={pose.position.x:+.2f} '
                          f'y={pose.position.y:+.2f} '
                          f'θ={yaw:+.0f}°')
        self.pose_from_ros = True

    def _refresh_badges(self):
        if self.closing:
            return
        # DDS 发现不稳定时（多网卡 / 代理 TUN 抢多播），话题可能一直收不到。
        # 2.5 s 后仍未收到就降级为 gz 传输层轮询，保证位姿显示可用。
        if (not self.pose_from_ros
                and time.monotonic() - self.started_at > 2.5):
            pose = _read_pose(self.entity_name, timeout=3.0)
            if pose is None:
                self.pose_text = f'读不到 {self.entity_name} 的位姿'
            else:
                self.pose_text = (f'位姿 x={pose[0]:+.2f} y={pose[1]:+.2f} '
                                  f'θ={math.degrees(pose[3]):+.0f}°（gz 直读）')
        self.badge_pose.setText(self.pose_text)
        self.badge_link.setText(f'传送：{self.teleport_text}')

    def _refresh_status(self):
        if not self.held:
            return
        forward, lateral, rotation = self._combined_command()
        self.badge_cmd.setText(
            f'当前指令 vx {forward:+.2f} · vy {lateral:+.2f} '
            f'· wz {rotation:+.2f}')
        self.status_label.setText(
            f'正在按住控制（{self.publish_rate:.0f} Hz）：'
            f'vx={forward:+.2f} m/s，'
            f'vy={lateral:+.2f} m/s，'
            f'wz={rotation:+.2f} rad/s'
        )

    def _update_idle_status(self):
        if not hasattr(self, 'status_label'):
            return
        self.badge_cmd.setText('当前指令 vx +0.00 · vy +0.00 · wz +0.00')
        self.status_label.setText(
            '未按键：底盘停止，不发送 /cmd_vel。'
            '按住方向按钮（或 WASD / QE）开始运动，松开立即停车。'
        )

    def _spin_ros(self):
        if self.closing or self.node is None or not rclpy.ok():
            self.spin_timer.stop()
            return
        try:
            rclpy.spin_once(self.node, timeout_sec=0.0)
        except Exception:
            self.spin_timer.stop()

    # ---------------------------------------------------------------- 事件
    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Escape, Qt.Key_Space):
            self._stop_motion()
            event.accept()
            return
        vector = KEY_VECTORS.get(event.key())
        if vector is not None and not event.isAutoRepeat():
            self._press_vector(vector)
            event.accept()
            return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        vector = KEY_VECTORS.get(event.key())
        if vector is not None and not event.isAutoRepeat():
            self._release_vector(vector)
            event.accept()
            return
        super().keyReleaseEvent(event)

    def changeEvent(self, event):
        if event.type() == QEvent.WindowDeactivate:
            self._stop_motion()
        super().changeEvent(event)

    def closeEvent(self, event):
        self._stop_motion()
        self.closing = True
        self.spin_timer.stop()
        self.publish_timer.stop()
        self.pose_timer.stop()
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        if rclpy.ok():
            rclpy.shutdown()
        event.accept()


def _yaw_from_quaternion(quaternion):
    """四元数取偏航角。"""
    siny = 2.0 * (quaternion.w * quaternion.z
                  + quaternion.x * quaternion.y)
    cosy = 1.0 - 2.0 * (quaternion.y * quaternion.y
                        + quaternion.z * quaternion.z)
    return math.atan2(siny, cosy)


def main(args=None):
    rclpy.init(args=args)
    node = Node('chassis_gui')
    node.declare_parameter('publish_rate', 20.0)
    node.declare_parameter('linear_limit', 1.0)
    node.declare_parameter('angular_limit', 1.5)
    node.declare_parameter('entity', 'r2027_robot')

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_args: app.quit())
    window = ChassisGui(node)
    window.show()
    exit_code = app.exec_()
    window._stop_motion()
    if window.node is not None:
        window.node.destroy_node()
        window.node = None
    if rclpy.ok():
        rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
