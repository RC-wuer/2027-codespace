# Gazebo 仿真

## 1. 场地从哪来

`src/rb2027_sim/worlds/field.world` 由 `tools/gen_assets.py` 从 `field.yaml` 生成，
不是手写模型。改了场地尺寸后重新生成即可，导航地图与仿真永远一致。

```bash
python tools/gen_assets.py --world
```

世界里有 97 个静态模型：地面、四条围栏、L1 平台与带缺口的围栏、L2 平台与 4 个
中点台阶、两侧坡道/传递区/阶梯、中央隔板、五色石立柱与球、10 个建塔处标记、
5×5 塔顶、两摞储存方块。

坡道是绕 x 轴倾斜 9.73° 的板：`length = sqrt(3.5² + 0.6²) = 3.551 m`。
台阶是 4 级 150 mm（与规则 2.16 的 3 级矛盾，见 `docs/FIELD.md`）。

## 2. 启动

```bash
# 场地 + 机械动作桩
ros2 launch rb2027_sim sim.launch.py

# 机器人（底盘同学的包），示例语义：
ros2 launch <chassis_pkg> spawn.launch.py x:=-5.155 y:=-5.155 z:=0.05 yaw:=1.5708

# 导航（仿真里 odom 已由 Gazebo 插件提供，跳过 LIO）
ros2 launch rb2027_bringup bringup.launch.py \
    team:=red start_zone:=S1 use_external_odom:=true use_sim_time:=true

# 开跑
ros2 service call /rb2027/mission/start std_srvs/srv/Trigger
```

注意 `use_external_odom:=true` 时本栈**不启动 LIO**，但 `map_anchor` 仍在工作：
它把 Gazebo 的 `odom` 原点钉到启动区。若 Gazebo 插件的 odom 已经是场地坐标，
把 `map_anchor` 的起始位姿设成 `0,0,0` 即可。

## 3. 机器人侧的四个必填项

1. `base_link` 必须存在，且为车体几何中心
2. 差分/全向插件发布 `odom → base_link` 与 `/odom`（twist 不能恒为 0）
3. 激光雷达插件的点云接到 `/cloud_registered_body`（本栈的 scanner 会转成 `/scan`）
   或者直接把 `cloud_in` 参数改成底盘实际的话题
4. `use_sim_time:=true` 要传给所有节点，否则 TF 时间戳对不上

## 4. 只测导航，不测机械

`sim.launch.py` 默认起 `manip_stub`：每个动作固定 2 s 后返回成功。
它**不抓取、不放塔**，只为了让状态机跑完整流程。

```bash
ros2 run rb2027_sim manip_stub --ros-args -p duration:=0.5   # 加速联调
```

## 5. 分段调试

```bash
# 只测上坡
ros2 action send_goal /rb2027/climb_ramp rb2027_interfaces/action/Climb \
  "{direction: up, start_x: -3.5, start_y: 2.7, end_x: -3.5, end_y: -0.8, yaw: 1.5708, speed: 0.3, rise: 0.6, timeout_sec: 25}"

# 只测对接
ros2 action send_goal /rb2027/dock rb2027_interfaces/action/Dock \
  "{x: -3.45, y: -1.3, yaw: 3.1416, tol_xy: 0.02, tol_yaw: 0.03, use_nav2: false, pre_dock_distance: 0.35, timeout_sec: 15}"

# 看层级
ros2 topic echo /rb2027/level
```

## 5.5 暂停 / 恢复联调

```bash
# 跑到一半暂停（相当于裁判喊停）
ros2 service call /rb2027/pause std_srvs/srv/Trigger
ros2 topic echo /rb2027/pause_state          # paused: true
ros2 topic echo /rb2027/mission/state        # state 停在当前阶段，paused: true

# 恢复：任务从当前步骤继续，不会重头跑
ros2 service call /rb2027/resume std_srvs/srv/Trigger

# 强制重试的 15 s 最短停留（规则 5.3.3）
ros2 service call /rb2027/set_pause rb2027_interfaces/srv/SetPause \
  "{paused: true, reason: forced_retry, hold_sec: 15.0}"
ros2 service call /rb2027/resume std_srvs/srv/Trigger   # 15 s 内会 success=false
```

观察点：暂停瞬间 `/cmd_vel` 与 `/nav_cmd_vel` 应该被 20 Hz 零速覆盖；
恢复后 Nav2 重新收到同一个目标点，`/rb2027/mission/state` 的 `step` 不变。

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| Nav2 一直 "Timed out waiting for transform" | `map_anchor` 没起 / base_link 未发布 | `ros2 run tf2_ros tf2_echo map base_link` |
| 切换层级后规划失败 | map_server 没加载新图 | `ros2 lifecycle get /map_server`，看 `load_map` 日志 |
| 坡道口原地打转 | 爬坡 action 的 yaw 参数与实车朝向相反 | 检查 `ramp_climb` 的 `path_yaw` 计算 |
| 机器人穿过围栏 | 地图没重新生成 / 加载了旧图 | `python tools/gen_assets.py --maps` 后重启 |
| Gazebo 卡在 0 时间 | `use_sim_time` 未传全 | 全部节点统一 `true` |

## 7. 与实车的差异

- 仿真里轮子不打滑，坡道一定上得去；实车要按 `docs/NAV_DESIGN.md` 调 `speed`
- 仿真方块是刚体，不会被塔顶/塔基卡住；实车的 350×350 纸箱有变形
- 仿真没有对手机器人；对抗避让只能靠实车/双车仿真补
