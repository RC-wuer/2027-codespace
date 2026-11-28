# MID360 / 三算法迁移验收（2026-11-28）

## 范围与结论

扫描 `src` 的全部 package.xml，共 **31 包**，路径见 [功能包清单](lio_packages.md)。
统一入口是 `robocon_bringup/navigation_mid360.launch.py`，`bringup.launch.py` 也转入该入口。
未启动真实硬件、RViz、Wuer 分组、仿真机器人或导航控制；未发布测量、速度或导航目标；未执行 git commit。

用户确认没有实车安装测量/CAD 数据。因此安装外参默认关闭，**不发布假定零的安装 TF**。
空载自检只验证程序、参数、DDS 节点与话题端点，不代表实际点云/TF、配准、里程计精度或导航通过。

## 迁移清单

| 对象 | 排查与变更 |
| --- | --- |
| Odin 驱动、话题、TF、裁剪配置 | 当前源码在本轮开始前已清理有效引用；没有发现需删除的纯 Odin 配置。本轮不删除不确定地图/标定，不创建备份 |
| 全局不区分大小写搜索 | 保留完整 `rg -ni odin src` 和用户要求的 `grep -rni "odin" src` 结果；`encoding/decoding` 等包含相同子串，不能机械删除。共 342 行命中；唯一语义相关源码引用是 test_resources.py 中防旧驱动回归的测试集合，不是有效启动配置 |
| MID360 驱动 | 新统一入口只使用 livox_ros_driver2、xfer_format=1、/livox/lidar CustomMsg、/livox/imu Imu；enable_driver=false 完全跳过驱动 |
| FAST-LIO | odom 与可配置 body_frame；SensorDataQoS；当前周期协方差、子坐标系线速度；mapping.launch 默认 use_sim_time=false、rviz=true |
| Point-LIO | 恢复 CustomMsg 输入及依赖，真实 offset_time ns→ms；修复原生 PointCloud2-only 实现与 MID360 配置不匹配；统一 /Odometry、odom、机体云帧；补 use_sim_time；运行输出离开源码树 |
| Super-LIO | 保持公共话题；补 body_frame 接口，use_sim_time 显式布尔传入算法/RViz；basic 保持不变 |
| 三算法选择 | lio_algo 默认 super_lio，仅允许 fast_lio/point_lio/super_lio；IncludeLaunchDescription + IfCondition 互斥，GroupAction 隔离原始话题/TF，只有一套算法运行 |
| 下游裁剪/避障/Nav2 | 公共世界云 odom、机体云 base_link、/Odometry；裁剪输出 /perception/cloud_filtered；两套 Nav2 的基座/局部世界帧及里程计统一。Wuer 投影默认新话题/base_link，高度区间仍显式提供 |
| 裁剪运行修复 | 使用点云时间查 TF；支持混合字段类型；修正 Humble logger 调用和 ROS libexec 安装布局（新增 setup.cfg）；TF 不可用时不将未裁剪点云送下游；正常处理 SIGINT |
| BR 与任务 | BR 没有轮式里程计，不订阅 LIO；保留 /cmd_vel 接口，不将导航输出接入。Wuer 空分组不自动启用。仿真独立轮式 /odom 不冒充实车 LIO 输出 |
| 许可证、来源、配置 | 保留原生包名/许可、mid360.yaml；ament 定位资源，不编辑 install；vendor 改动记录于 third_party.md |

## 输出与安装偏置

安装配置：`src/robocon_bringup/config/hardware/mid360_mounting.yaml`。

- `enabled: false`：x/y/z/roll/pitch/yaw 是未测量占位，不生成安装 TF；算法原始数据位于 `/lio/raw/*`，机体帧为 `mid360_imu`；仅转发 `/cloud_registered` 世界云，抑制 `/Odometry`、`/cloud_registered_body` 和 odom→base_link 消息。空载时公共发布者存在不等于有数据。
- 填入测量并开启：x/y/z 为 **IMU 原点在底盘中心 base_link 内的位置**（米），roll/pitch/yaw 为该 IMU 相对底盘的固定轴旋转（弧度）。转换关系 `T_odom_base = T_odom_imu × inverse(T_base_imu)`；机体云也实际旋转/平移，不是仅改 frame_id。
- 静态节点结构：`base_to_mid360_imu` 发布 base_link→mid360_imu，`mid360_imu_to_lidar` 发布 mid360_imu→livox_frame。后者默认是原配置中的内部雷达/IMU 外参，独立于安装偏置，须现场核对。
- 内部雷达/IMU 外参位置：FAST-LIO `robocon_bringup/config/localization/mid360.yaml` 的 mapping.extrinsic_T/R；Point-LIO `vendor/point_lio/config/mid360.yaml` 的同名项；Super-LIO `vendor/super_lio/super_lio/config/livox_360.yaml` 的 lio.extrinsic.lidar_imu。默认三者一致。FAST-LIO 关闭在线外参估计，避免与固定静态传感器 TF 分叉。
- 原生单算法直接 launch 的默认 base_link 仍是 IMU 原点；底盘集成使用统一入口，不能将原生入口当作已补偿安装偏置。
- 速度/协方差来自算法已有估计；FAST-LIO/Super-LIO 未提供完整角速度协方差，安装杆臂速度补偿仍受原始估计能力限制。底盘反馈、地面/障碍高度、足迹及控制参数未完成实车验收。

## 启动命令

以下硬件命令为操作文档，本轮没有执行。先填入实际安装配置并将 enabled 改为 true，核对 MID360 IP（hardware/MID360_config.json），再在获准实机调试时使用。示例 MOUNT 应替换为真实配置绝对路径。

```bash
cd ~/robocon_ws
source tools/env.bash
source install/setup.bash
MOUNT=/绝对路径/mid360_mounting.yaml

ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=fast_lio \
  use_sim_time:=false rviz:=true enable_driver:=true mounting_file:="$MOUNT"
ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=point_lio \
  use_sim_time:=false rviz:=true enable_driver:=true mounting_file:="$MOUNT"
ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=super_lio \
  use_sim_time:=false rviz:=true enable_driver:=true mounting_file:="$MOUNT"
```

**三条命令择一执行，切换前 Ctrl-C 退出上一模式。** 默认不启动底盘/导航。要启用点云 Nav2，另加
`enable_navigation:=true map:=/绝对路径/r2027_map.yaml`；仍需要真实 map→odom 定位，autostart 默认 false。
没有新二维地图时不要启用导航。裁剪 box_half_xy/front_margin 位于
`src/wuer_rc/wuer_config/config/cloud_crop_filter.yaml`，保留现有值供实车核验；统一入口使用源码安装模板，
不覆盖 runtime/wuer/config 现场副本。

离线 bag（每次只启动一套，回放终端与算法终端均设置同一域）：

```bash
source ~/robocon_ws/tools/env.bash
source ~/robocon_ws/install/setup.bash
export ROS_DOMAIN_ID=163 ROS_LOCALHOST_ONLY=1

ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=fast_lio \
  use_sim_time:=true rviz:=false enable_driver:=false
ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=point_lio \
  use_sim_time:=true rviz:=false enable_driver:=false
ros2 launch robocon_bringup navigation_mid360.launch.py lio_algo:=super_lio \
  use_sim_time:=true rviz:=false enable_driver:=false

# 另一个同域终端，bag 必须含 CustomMsg/Imu；只回放原始输入，避免旧 TF/估计结果冲突。
ros2 bag play /绝对路径/bag --clock --topics /livox/lidar /livox/imu
```

离线命令同样三选一；无安装数据时只研究原始 IMU 位姿和世界云，公共底盘输出保持抑制。
若 bag 有经核实的安装偏置，附加 `mounting_file:=/绝对路径/该次采集的安装配置.yaml`。
当前没有实际 bag，本轮没有验证真实回放数据的时间同步或配准质量。

## 构建与验证

运行日志不纳入 Git。全量测试仍非全绿，62 项失败与此前记录数量相同，主要是既有格式/版权/XML 检查；没有关闭这些检查或改许可证。

| 项目 | 结果 |
| --- | --- |
| 指定全量 colcon 编译 | 最终 **31 包通过、0 编译错误**；requested_build_final.log。首次构建在更新会话规则时中断，恢复构建也已完成 31 包 |
| tools/robocon build | 31 包通过、0 编译错误；robocon_build.log。裁剪安装修复后又以此入口定向重建成功；robocon_build_packaging.log |
| tools/robocon check | 31 包、156 项可解析资源，PASS；check_final.log |
| tools/robocon test | 全量 192 个测试记录：0 errors、62 failures、27 skipped（含 CTest 包装与 lint 子项，不等于独立功能用例）；功能契约 15+10 项及 Point-LIO CustomMsg 1 项通过，历史 lint 失败保留；test.log |
| 三模式 3 秒空载 | **全部 PASS**；域 163、enable_driver=false、use_sim_time=true、rviz=false；smoke/result.json |
| basic SHA256 | 12 个文件与修改前逐一一致；audit.json |

### 三模式节点与话题自检

| 模式 | 所选算法节点 | 共同节点 | 启动后的空载等待 | 退出/残留 |
| --- | --- | --- | --- | --- |
| fast_lio | laser_mapping | lio_frame_adapter、cloud_crop_filter | 3.028 s | exit 0、无强杀、无残留 |
| point_lio | laserMapping | 同上 | 3.028 s | exit 0、无强杀、无残留 |
| super_lio | super_lio_node | 同上 | 3.026 s | exit 0、无强杀、无残留 |

三者均确认：/livox/lidar 为 livox_ros_driver2/msg/CustomMsg，/livox/imu 为 sensor_msgs/msg/Imu；
/Odometry 为 nav_msgs/msg/Odometry，/cloud_registered、/cloud_registered_body 和
/perception/cloud_filtered 为 sensor_msgs/msg/PointCloud2。每个公共 LIO 输出只有
lio_frame_adapter 一个发布者，三个 /lio/raw 输出只有所选算法一个发布者。
所有三个节点 use_sim_time 均为 true；雷达/IMU 输入、/cmd_vel、/tf_static 发布者为 0。
未发布测量或时钟，因此这里只验证端点，**没有实际 LIO 消息或 TF 估计可验收**。

首次启动暴露 cloud_crop_filter 缺少 ROS libexec 安装规则，已补 setup.cfg 并重新全量构建。
该次 launch 异常退出时留下的本次适配器进程已按准确 PID 清理；自检工具补充仅清理自身
进程组的失败收尾。最终三个模式都无强杀、无残留。初次失败证据保存在
smoke_initial_launch.log，最终成功证据在 smoke/。未对其他 ROS 域或无关进程做清理。

复现：

```bash
source tools/env.bash
MAKEFLAGS="-j2" colcon build --executor sequential --event-handlers console_direct+ status- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" ROBOCON_BUILD_JOBS=2 tools/robocon build
source install/setup.bash
tools/robocon check
tools/robocon test
tools/robocon exec python3 -B tools/offline_smoke.py --profile lio
grep -rni "odin" ~/robocon_ws/src
git status -s
```

日志目录 `runtime/lio_migration/`；自检记录每模式节点、输入类型、公共/原始输出发布者、
use_sim_time、实际等待时长、退出码和剩余节点。自检不发布 /clock，也不伪造数据。

## Git 状态

开始时 `git status -s` 为空；最终为 **36 条已跟踪文件修改（ M）+ 9 条新增路径（??）**，无暂存项、无删除项。9 条新增路径包含两个目录条目，详单在 runtime/lio_migration/git_status.txt。

- 主工程：统一 launch、共用外参适配脚本/配置/测试、裁剪节点与安装规则、Nav2 参数、Wuer 帧默认值。
- vendor：FAST-LIO 输出帧/速度/QoS；Point-LIO CustomMsg、输出与日志、launch、输入测试；Super-LIO body_frame/launch。basic 无改动。
- 工具/文档：offline_smoke 的 lio 模式及自检工具、README/ARCHITECTURE/AGENTS 和验证/来源文档、新包清单与本报告。
- `git diff --check` 通过。未新增运行产物到版本控制，未执行 git commit、git add、推送或删除备份。
