# 接口契约

导航只负责「把人送到位并停下来」，抓取、举升、放塔由机械/视觉节点实现。

## 1. 本栈提供的接口

### 话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 导航 → 底盘 | `linear.x` 前、`linear.y` 左、`angular.z` 偏航角速度（全向） |
| `/nav_cmd_vel` | `geometry_msgs/Twist` | Nav2 → 底盘 | 与上面同义，供底盘侧做仲裁 |
| `/rb2027/level` | `rb2027_interfaces/LevelState` | 导航内部 | 当前层 `ground/l1/l2` + z |
| `/rb2027/mission/state` | `rb2027_interfaces/MissionState` | 导航 → 上位机 | 任务状态、进度、剩余时间 |
| `/rb2027/safety/stop` | `std_msgs/Bool` | 导航 → 底盘 | **true 必须立即断使能/刹车** |
| `/rb2027/pause_state` | `rb2027_interfaces/PauseState` | 暂停管理 → 全体 | 裁判暂停状态；**机械节点也必须订阅** |
| `/rb2027/field_markers` | `visualization_msgs/MarkerArray` | 导航 → RViz | 场地与站点可视化 |

### 服务

| 服务 | 类型 | 说明 |
|---|---|---|
| `/rb2027/mission/start` | `std_srvs/Trigger` | 开始自动比赛 |
| `/rb2027/mission/stop` | `std_srvs/Trigger` | 中止 |
| `/rb2027/mission/reset` | `rb2027_interfaces/ResetMission` | 重试复位：回 L1 重试区/启动区，保留进度，可带 15 s 停留 |
| `/rb2027/mission/end` | `std_srvs/Trigger` | 比赛结束哨声：立即停所有动作（规则 4.6.1） |
| `/rb2027/clear_safety` | `std_srvs/Trigger` | 清除围栏锁存的安全停止（之后仍需 resume） |
| `/rb2027/set_footprint` | `rb2027_interfaces/SetFootprint` | 作业时放大围栏判定外廓（规则 11.7） |
| `/rb2027/pause` | `std_srvs/Trigger` | 裁判喊停：立即停，任务状态保留 |
| `/rb2027/resume` | `std_srvs/Trigger` | 恢复；强制重试未满 15 s 会被拒绝 |
| `/rb2027/set_pause` | `rb2027_interfaces/SetPause` | 带 `reason` / `hold_sec` 的暂停控制 |
| `/rb2027/set_level` | `rb2027_interfaces/SetLevel` | 强制层级（调试用） |
| `/map_server/load_map` | `nav2_msgs/LoadMap` | 内部使用，别手动调 |

### Action

| Action | 类型 | 说明 |
|---|---|---|
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | Nav2 标准 |
| `/rb2027/climb_ramp` | `rb2027_interfaces/Climb` | 直线爬坡/跨台阶 |
| `/rb2027/dock` | `rb2027_interfaces/Dock` | 精确对接 |
| `/manip/execute` | `rb2027_interfaces/Manipulate` | **调机械节点**，见下 |

## 2. 机械同学需要实现的契约

实现一个 Action Server：`/manip/execute`，类型 `rb2027_interfaces/action/Manipulate`。

```yaml
goal:
  kind: pick | place | flip | receive_ball   # receive_ball = 从 TR 直接接五色石
  item: base | mid | top | ball | any   # 规则 8.1.6b：必须按塔基→中段→塔顶
  station: TRANSFER | L2_NE | ... # 站点名，便于打日志
  x, y, yaw                      # 导航已对好的位姿（field 系）
  level: 0|1|2                   # ground / l1 / l2
  target_z                       # 放置面高度：L1 塔基 0.60 / 中段 0.95 / 塔顶 1.30；
                                 # L2 塔基 0.90 / 中段 1.25 / 塔顶 1.60；中央基座 1.70
  timeout_sec
feedback:
  phase, progress
result:
  success, message
```

约定：

0. **`item` 决定取哪一件**：同一个建塔处第 1/2/3 次分别传 `base/mid/top`。
   传错顺序 = 规则 8.1.6b 不得分。`kind=pick` 时按 item 在传递区选件，
   `kind=place` 时按 item 放到塔上。
1. **导航已经停稳并对好位**（±2 cm、±1.7°）。你不需要再动底盘；若必须微调，用
   `linear.x/y ≤ 0.05 m/s`，并在 `result.message` 里写清。
2. 动作期间**不得改变层级**（不要自己爬台阶）。
3. 一个 goal = 一次取或放。不要在一个 goal 里连续取两个。
4. `success=false` 会让任务进入 `FAULT`，整场结束。不确定时宁可在 3 s 内快速失败。
5. **不要订阅/发布任何与 TR 相关的信息**（规则 11.11 禁止 TR↔BR 通信）。

没有机械节点时，仿真里起 `manip_stub` 即可跑通全流程。

## 2.5 暂停/恢复契约（规则 11.4 / 5.3.3）

`pause_manager` 发布 `/rb2027/pause_state`，暂停期间以 20 Hz 向 `/cmd_vel`、`/nav_cmd_vel`
发零速。各节点必须遵守：

| 节点 | 行为 |
|---|---|
| `mission_manager` | 暂停时取消当前导航类 action；恢复后**重发同一步**，进度不丢 |
| `ramp_climb` / `docking` | 暂停时停住、延长超时，恢复后继续（坡上靠底盘刹车保持） |
| Nav2 | 由 `mission_manager` 取消 goal，恢复后重新下发 |
| **机械节点** | **必须订阅 `/rb2027/pause_state`**，`paused=true` 时冻结所有作动器并保存动作进度；`false` 时继续。导航**不会**取消进行中的 `Manipulate`（怕掉件） |
| 底盘 | 收到零速应主动刹车；坡道上不能溜车 |

强制重试（规则 5.3.3）：

```bash
ros2 service call /rb2027/set_pause rb2027_interfaces/srv/SetPause \
  "{paused: true, reason: forced_retry, hold_sec: 15.0}"
# 裁判允许后再恢复；15 s 内恢复会被拒绝
ros2 service call /rb2027/resume std_srvs/srv/Trigger
```

暂停 ≠ 安全急停：围栏越界的 `/rb2027/safety/stop` 是锁存的，必须显式清除；
暂停是可恢复的，且**不算人工干预**。

## 3. 底盘同学需要实现的契约

| 要求 | 说明 |
|---|---|
| `/cmd_vel` | 收到即执行，超时 200 ms 自动归零；支持 vx / vy / wz 同时给 |
| `odom → base_link` | **不要发**。本栈的 `lio_adapter` 负责这一帧 |
| `map → odom` | **不要发**。`map_anchor` 负责 |
| URDF | 提供 `base_link → lidar_link`，以及 `robot` 尺寸外廓 |
| `/scan` | 由本栈的 `pointcloud_to_laserscan` 生成，底盘侧不用发 |
| 急停 | 规则 12.2 要求物理有线急停，本栈的 `/rb2027/safety/stop` 只是软件层 |

四舵轮底盘（横移、不能原地转）也能用：DWB 已是全向模型，`max_vel_theta` 需按
实车降到 0.3 以下，`behavior_server` 的 `spin` 必须禁用。

## 4. 整场启动时序

```text
1. 底盘/传感器包      提供 /livox/lidar /livox/imu URDF TF
2. rb2027_lio         提供 /Odometry
3. rb2027_bringup     地图、Nav2、锚定、围栏、任务
4. 机械节点           实现 /manip/execute
5. 发 /rb2027/mission/start
```

Nav2 的 `map_server` 初始加载 `map_<team>_ground.yaml`，之后由 `level_manager` 换图。
