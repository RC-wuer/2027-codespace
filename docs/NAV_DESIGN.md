# 导航设计

## 1. 数据流

```text
Livox Mid-360 ──/livox/lidar,/livox/imu──> LIO (FAST-LIO2 / Point-LIO / Super-LIO)
                                              │ /Odometry
                                              ▼
                                        lio_adapter  ──TF──> odom -> base_link
                                              │ /odom
   map_anchor ──TF──> map -> odom             ▼
        │                              Nav2 (controller/planner/BT)
        │                                     │ /nav_cmd_vel
        ▼                                     ▼
   level_manager ──load_map──> map_server   bridge/chassis ──> 底盘
        │                                     ▲
        └──/rb2027/level──> geofence ─────────┘ 越界时发零速
                                              ▲
   mission_manager ──Dock/Climb/Manipulate──> ramp_climb / docking / 机械节点
```

## 2. 坐标系

| 帧 | 含义 | 谁发布 |
|---|---|---|
| `map` | 场地坐标，原点=场心，+x 指蓝队，+y 指北 | 静态定义 |
| `odom` | LIO 启动时的原点 | `map_anchor` 发 map→odom |
| `base_link` | 车体 | `lio_adapter` 发 odom→base_link |
| `lidar_link` | Mid-360 | 底盘 URDF |

`map_anchor` 用「启动区已知位姿」把 odom 钉到场地：BR 每次都在 700×700 区内、
朝向固定，这个初值误差小于 5 cm。需要重定位时往 `/initialpose` 发一次即可重算。

> 不要把 LIO 自带的 `camera_init -> body` 再接到 `base_link` 上，否则 base_link 会有两个父节点。

## 3. 分层导航（关键设计）

2D Nav2 没有 z，所以做三张同原点地图：

| 层 | 地图 | 内容 |
|---|---|---|
| ground | `map_<team>_ground.pgm` | 地面可行驶区；L1 平台、两侧坡道条带、隔板 = 占据 |
| l1 | `map_<team>_l1.pgm` | L1 面；L2 整块占据，只留 4 个台阶缺口；西/东围栏缺口通向传递区 |
| l2 | `map_<team>_l2.pgm` | L2 面，层外全部占据 |

- 切换由 `level_manager` 负责：`/map_server/load_map` + 清空两张 costmap
- 判定依据是 `base_link` 的 z，带迟滞：0.30 进 L1、0.22 回地面、0.75 进 L2、0.68 回 L1
- 任务层也可以强制 `/rb2027/set_level`，避免爬坡途中 z 抖动导致地图来回切
- 三张图共用同一 `origin` 与分辨率，目标点坐标不需要换算

## 4. 坡道为什么不用 Nav2

坡道净宽 **1.0 m**，机器人 **0.7 m**，左右各剩 0.15 m。InflationLayer 把
内切半径内的格子标为致命，规划器还能过，但代价极高、路径贴边，稍有噪声就被判死。
而且 2D 规划根本不理解 600 mm 高差。

所以：

- 坡道在 ground 地图上标为**占据**，Nav2 永远不会规划进去
- `ramp_climb` 用「直线 + 横向纠偏 + 限速 0.3 m/s + 终点减速」确定性通过
- 同一条直线逻辑复用于 L2 的 300 mm 台阶

爬坡参数在 `ramp_climb` 节点：`lateral_kp`、`max_lateral`、`yaw_kp`、`end_slowdown`。
坡道摩擦小、轮子打滑时，把 `speed` 降到 0.25、把 `lateral_kp` 降到 0.8。

## 5. 对接

规则 8.1.1 要求交付物「完全在传递区中」，规则 3.5.1 要求塔的投影不超出 500×500。
所以最终定位由闭环保证：

1. Nav2 送到预对接点（目标后退 0.35 m）
2. `docking` 用 `map→base_link` 做比例控制，输出 `/cmd_vel`
3. 进入 ±2 cm / ±1.7° 并稳定 0.4 s 才算成功

视觉同学可以在 `docking` 成功后接管最后几厘米（把 `tol_xy` 设小，或在
`Manipulate` 里做视觉伺服）。

## 6. 规则围栏

`geofence` 独立于 costmap，按车体真实外廓（四角 + 四边中点）逐点判断：

- 每点必须在当前层的允许区内（`field_model.allowed_rects`）
- 每点必须满足「不进入对方专属半场」（规则 6.2.2），公共区例外
- 越界立即向 `/cmd_vel` 和 `/nav_cmd_vel` 发零速，并置 `/rb2027/safety/stop`

地图是「物理上过不去」，围栏是「规则上不允许」，两者互补。
TR 的越界判罚只针对 TR（规则 3.2.1），BR 的约束是不得回地面（规则 4.3.2）。

## 7. 任务状态机

```text
IDLE
 └─ start ─> GROUND_TO_RAMP: Nav2 到 (-3.5, +3.3)
      └─> CLIMB_UP: 直线爬 3.5 m / 0.6 m 高
           └─> ENTER_L1: 切 l1 地图，进 L1
                └─> SERVE 循环：
                      goto_transfer -> pick
                      goto_site(level) -> dock -> place
                      （L2 需要：到台阶外侧 -> 跨 0.3 m -> 切 l2 -> 对接）
                     └─> DONE / FAULT
```

- 每个动作失败一次即 `FAULT`，并发零速。比赛只剩 25 s 余量，重试没有价值。
- `deadline_sec` 默认 165 s，到点主动结束，避免超时还在动。
- 机械节点未启动时**动作直接失败**，绝不"跳过并记进度"——否则会空跑一圈把 6 次放置
  全记为完成，重启后按规则 5.3.2 恢复，永远不补建。纯导航联调请起 `manip_stub`。

### 时间预算（红队，0.6 m/s 等效）

| 段 | 距离 | 估时 |
|---|---|---|
| 起点→坡道 | ~9 m | 18 s |
| 上坡 | 3.5 m | 12 s |
| 传递区↔L1 建塔处 | 4~6 m | 10 s |
| 一次取+放 | — | 15~20 s |

两座塔（6 次取放）≈ 150 s，已经贴线。**导航的目标不是"能到"，是"每次都一样快"。**

## 7.5 暂停 / 恢复（规则 11.4、5.3.3）

裁判喊停时必须立刻停，恢复后**继续原任务**，不能重新开始。

```text
/rb2027/pause  ──> PauseController.paused = true
                   ├─ 20 Hz 向 /cmd_vel、/nav_cmd_vel 发零速（压住任何残余输出）
                   ├─ mission_manager 取消当前 Nav2 / Climb / Dock goal
                   ├─ ramp_climb / docking 原地冻结，超时暂停计时
                   └─ 机械节点订阅 /rb2027/pause_state 自己冻结（导航不取消 Manipulate）
/rb2027/resume ──> mission_manager 重发**被打断的同一步**
```

实现要点：

- 导航类动作（Nav2 / Climb / Dock）可重入，暂停时取消、恢复后按当前位姿重新下发，
  等价于"从断点继续"。
- `Manipulate` 不可重入：半途取消会掉件。所以只等它自己冻结/继续，
  条件超时会把暂停时长补回去。
- 暂停期间**比赛计时不停**（与 6.8.2 的"计时不停"一致），`deadline_sec` 照常走。
- 强制重试：`SetPause{hold_sec: 15}`，15 s 内 `resume` 会被拒绝并返回剩余秒数。
- 与 `/rb2027/safety/stop` 的区别：safety_stop 锁存、必须显式清除；暂停可恢复。

## 7.6 重置 / 重试 / 过点记忆

进度落在 `~/.ros/rb2027_progress.json`（参数 `progress_file`），记录每个建塔处已完成几次。

```
/mission/reset {zone: l1_retry, keep_progress: true, hold_sec: 15, auto_start: true}
```

- `zone=l1_retry`：复位到 L1 重试区，切 l1 地图，任务从 SERVE 续跑，**不再重新爬坡**。
- `zone=start`：回地面启动区；仅用于重试（规则 4.3.2），代码会告警。
- `keep_progress=true`：已完成的放置保留（规则 5.3.2）。`false` = 全部重来。
- `hold_sec=15`：强制重试最短停留（规则 5.3.3），期间 `/rb2027/resume` 会被拒绝。
- `auto_start=true`：复位后立刻继续（若在 hold 中会等解除）。

"过点"的判定是**放置成功**，不是路过：

```
pick(item=base) -> place(site=base) -> progress.mark(site)
pick(item=mid)  -> place(site=mid)  -> progress.mark(site)
pick(item=top)  -> place(site=top)  -> progress.mark(site)
```

`item` 由该点位已完成次数推导，保证规则 8.1.6b 的顺序。
进程重启后自动加载进度，从第一个未完成的点位继续。

## 8. 已知限制 / 待现场确认

| 项 | 说明 | 处理 |
|---|---|---|
| 200 mm 塔顶看不见 | 水平激光在 0.4 m，塔顶只有 0.2 m 高，扫描不到 | 棋盘区必须视觉；导航只负责到固定站位 |
| L1→L2 台阶位置 | 规则 1.1 与 2.16 矛盾 | `field.yaml: l2_access` 标 `verify: true`，现场量 4 个台阶中心再改 |
| 阶梯级数 | 3×150=450 ≠ 600 | 模型按 4 级 150；若现场 3 级，改 `stairs.steps/riser` |
| 坡道坡度 | 9.7°，摩擦依赖场地漆面 | 实测后调 `ramp_climb.speed` |
| 机器人外廓 | 由底盘同学确定 | 改 `field.yaml: robot` 后重跑 `gen_assets.py` 前先更新 nav2.yaml 的 `robot_radius` |
| 尺寸公差 ±5% | 规则 13.2 | 所有站点用现场复核值覆盖，不要用图纸值硬跑 |

## 9. LIO 选择

三套算法输出必须一致：`/Odometry` + `/cloud_registered_body`。
`rb2027_lio/launch/lio.launch.py` 会按 `algorithm` 参数探测上游包：

```bash
ros2 launch rb2027_bringup bringup.launch.py lio:=fastlio      # 默认
ros2 launch rb2027_bringup bringup.launch.py lio:=pointlio \
     upstream_launch:=point_lio/mapping_pointlio.launch.py
```

选型建议：

- **FAST-LIO2**：默认。成熟、10 fps 足够。
- **Point-LIO**：旋转更猛、点云更稀疏时更稳（不做特征提取，连续时间传播）。
- **Super-LIO**：轻量、CPU 占用低。Nav2 抢 CPU 时做对照。

三者的 `extrinsic_T/R` 必须用同一份标定，否则切换后位姿不连续。
