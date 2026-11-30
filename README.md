# ROBOCON 2027 女娲补天 — BR 导航栈

建筑机器人 BR 的完整导航栈：Mid-360 + LIO（FAST-LIO2 / Point-LIO / Super-LIO 可切换）
→ Nav2 分层导航 → 自动比赛任务编排。

- 规则依据：`第二十六届全国大学生机器人大赛女娲补天竞技赛规则 V3`（2026-10）
- 场地依据：规则正文 + 附录 3「比赛场地尺寸」
- 目标：起点 → 地面行驶到坡 → 上坡 → 传递区/L1 → 上层（L1/L2）持续活动
- 不负责：夹爪、举升、方块抓取与放塔（由机械/视觉同学实现，接口见 `docs/INTERFACES.md`）

## 目录

```text
2027比赛/
├── docs/            场地几何、设计说明、接口契约、仿真说明
├── tools/           gen_assets.py（生成地图/禁区图/Gazebo world）、check_assets.py
├── src/
│   ├── rb2027_interfaces/   自定义 msg / srv / action
│   ├── rb2027_field/        场地模型（单一真值源 field.yaml）+ Python 几何库
│   ├── rb2027_lio/          LIO 启动与切换 + odom 适配器
│   ├── rb2027_nav/          导航节点：任务编排、层级管理、地理围栏、爬坡、对接
│   ├── rb2027_bringup/      Nav2 参数、三张分层地图、总启动
│   └── rb2027_sim/          Gazebo 场地、仿真启动、机械动作桩
└── tests/           纯 Python 单元测试（不依赖 ROS）
```

## 快速开始（Linux + ROS 2 Humble）

> **先把目录名改成 ASCII**（例如 `~/ros2_ws` 下建 `robocon2027`）。中文路径会让
> `colcon`、`ament` 的部分工具链出问题，实车机器上不要用 `2027比赛`。

```bash
# 1. 生成地图与 Gazebo 场地（Windows/Linux 均可，只需 numpy + pyyaml）
python tools/gen_assets.py
python tools/check_assets.py

# 2. 编译（在工作区根目录，即包含 src/ 的那一层）
colcon build --symlink-install
source install/setup.bash

# 3. 仿真（机器人本体由底盘同学的包 spawn）
ros2 launch rb2027_sim sim.launch.py
ros2 launch rb2027_bringup bringup.launch.py \
    team:=red start_zone:=S1 use_external_odom:=true use_sim_time:=true

# 4. 实车
ros2 launch rb2027_bringup bringup.launch.py team:=red start_zone:=S1 lio:=fastlio
ros2 service call /rb2027/mission/start std_srvs/srv/Trigger
```

## 比赛操作（服务）

```bash
ros2 service call /rb2027/mission/start  std_srvs/srv/Trigger
ros2 service call /rb2027/pause          std_srvs/srv/Trigger   # 裁判喊停
ros2 service call /rb2027/resume         std_srvs/srv/Trigger
ros2 service call /rb2027/mission/end    std_srvs/srv/Trigger   # 终场哨
# 重试：队员把车搬到 L1 重试区后
ros2 service call /rb2027/mission/reset rb2027_interfaces/srv/ResetMission \
  "{zone: l1_retry, keep_progress: true, hold_sec: 15.0, auto_start: true}"
```

## 设计要点

1. **单一真值源**：所有坐标只在 `src/rb2027_field/config/field.yaml` 里写一次，
   地图、Gazebo、航点、禁区全部由它生成。
2. **三层处理**：地面 / L1 / L2 各一张 2D 地图，`level_manager` 依据 LIO 的 z 切换，
   地图共用同一 XY 原点，切换不影响目标点。
3. **坡道不进 2D 规划**：坡道在 2D 地图上标为占据，由 `ramp_climb` 直线爬坡，
   避免 1.0 m 宽通道被膨胀层判成不可通行。
4. **规则硬约束**：地理围栏独立于 costmap，越过 L1 边界垂直平面即急停（规则 3.2.1/4.3.1/6.2.1）。
5. **不许通信**：BR 不接收 TR 的位姿或到位信号（规则 11.11），只靠自身感知与固定时序。
6. **机械动作解耦**：导航结束即调用 `Manipulate` action，抓取/放塔由另一节点实现。

## 状态

- [x] 场地模型与三张地图
- [x] Nav2 分层参数（Humble）
- [x] 任务状态机（全自动）
- [x] 地理围栏、爬坡、对接
- [x] 裁判暂停/恢复（规则 11.4）、强制重试 15 s 停留（规则 5.3.3）
- [x] 重置/重试入口（回 L1 重试区、保留进度）、过点进度持久化
- [x] 规则符合性核对见 `docs/RULES.md`
- [x] Gazebo 场地生成
- [ ] 实车标定（机器人外廓、雷达外参、坡道摩擦）— 待另一位同学的底盘参数
- [ ] Point-LIO / Super-LIO 上游源码放入后联调（当前只留可插拔骨架）
