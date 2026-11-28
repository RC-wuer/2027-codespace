# Robocon ROS 2 工程

Ubuntu 22.04 / ROS 2 Humble。当前底盘基线为 `chassis_driver_BR`，传感器采用 MID360；Wuer 保留为上层算法参考；**场地和地图资源只采用最新 `r2027_gazebo_model_copy`**。输入均在同一个工作区，保留原生功能包名。

旧 field_01、Wuer PGM/YAML、参考 PCD/XCF、历史对齐参数和旧 Gazebo 模型缓存已从工作目录移除。此前的本地 tar 备份、历史归档和旧 RViz 参考副本已按 2026-11-23 的明确要求删除，当前没有这些历史恢复点。R2027 输入提供三维场地，**没有二维 Nav2 栅格地图**；目前导航必须明确指定由新场地生成的地图，不能直接启动整机自主导航。

当前扫描到 31 个 ROS 包（完整清单见 docs/lio_packages.md）；R2027 无机器人场地加载有历史验证记录。真实雷达、底盘、视觉、机器人运动没有验证。完整测试存在导入代码的 lint 基线失败，详见 [验证记录](docs/validation.md)。

旧硬件驱动已清理。2026-11-28：统一入口 `navigation_mid360.launch.py` 支持
`lio_algo:=fast_lio|point_lio|super_lio`，默认 Super-LIO，三者互斥。使用 MID360
CustomMsg `/livox/lidar` 和 `/livox/imu`；详情与验收见 [三算法迁移报告](docs/lio_migration_report.md)。

**安装偏置目前没有实测值**。`config/hardware/mid360_mounting.yaml` 保留
x/y/z/roll/pitch/yaw 与 enabled 开关，默认关闭，不发布假定零安装 TF。
算法原始结果位于 `/lio/raw/*`，IMU 帧为 mid360_imu；开启实测标定后适配层发布
`/Odometry`、`/cloud_registered_body` 和 `odom→base_link`。世界云 `/cloud_registered`
使用 odom。未标定时只转发世界云，底盘输出被抑制，不能用此状态导航。
原生算法单独入口的 base_link 仍只是 IMU 原点；底盘集成应使用统一入口。

## 建议先读

- [目录与文件详细说明](docs/directory_guide.md)：逐层解释每个目录、28 个功能包、关键源码/配置/资源的职责。
- [实际开发与调试手册](docs/development.md)：改算法去哪里、完整/局部编译、参数如何生效、运行顺序、日志定位、GDB/Python 调试、测试、Git 和赛前流程。
- [当前验证结果](docs/validation.md)：已通过与尚未完成的检查，避免把可构建等同于可比赛。

## 目录与所有权

```text
robocon_ws/
├── README.md / ARCHITECTURE.md / AGENTS.md
├── src/
│   ├── chassis_driver_BR/               BR 麦轮 USB CDC 驱动与唯一底盘配置
│   ├── wuer_rc/
│   │   ├── main/                       bridge、light、待适配状态机和进程管理/GUI
│   │   ├── vision/                     视觉、任务规划和导航控制
│   │   ├── interfaces_vis/             共享消息、服务、常量
│   │   ├── wuer_config/                配置模板与运行路径接口
│   │   ├── robot_navigation2/          主 Nav2 配置；不包含旧地图
│   │   ├── pcd2pgm/                    PCD → OccupancyGrid
│   │   ├── cloud_crop_filter/          点云裁剪
│   │   ├── pointcloud_to_laserscan/    点云 → LaserScan
│   │   ├── tools/                      原生 ROS 运维工具包
│   │   └── test/                       原生手工测试/集成测试程序
│   ├── simulation/
│   │   ├── robocon_gazebo/              R2027 场地、碰撞模型、摆放工具
│   │   └── r2027_robot_description/    新仿真机器人描述和驱动插件
│   ├── vendor/                         FAST-LIO、Livox 源码快照
│   ├── robocon_nav/                    LIO 共用点云 Nav2 参数
│   └── robocon_bringup/                统一启动入口、MID360/底盘配置和资源测试
├── tools/
│   ├── robocon / env.bash              唯一构建与环境入口
│   ├── check_workspace.py             静态与安装资源检查
│   ├── prepare_wuer.py                初始化可写配置，不覆盖已有项
│   ├── offline_sim_smoke.py            新场地无机器人验证
│   ├── offline_smoke.py                指定新地图后的 Nav2 离线检查
│   └── simulation/                    本次 R2027 输入的资源工具与模型母版
├── third_party/Livox-SDK2/             本地 SDK 源码
├── docs/                              操作、来源、验证和迁移证据
├── runtime/                           日志、可写配置、输出；不提交
├── deps/                              项目本地依赖安装；不提交
└── build/ install/ log/                当前工作区构建产物；不提交
```

完整 [功能包与依赖清单](docs/packages.md)、[Wuer 整合说明](docs/wuer_integration.md)、[R2027 场地说明](docs/simulation.md)。命名采用小写英文职责名；原生包名、`mid360.yaml`、`Livox-SDK2` 等不改名。不要建立嵌套工作区或修改 install 副本。

## 工具链与初始化

统一使用系统 Humble / Python 3.10、CMake、colcon、rosdep、Git。Gazebo 使用 Classic 11。原输入的 Pixi/Python 3.12 历史工作流已移除；不要与系统 Humble 混合 source。MuJoCo 是新增资源自带的独立示例，不是 ROS 构建依赖。

```bash
cd ~/robocon_ws
ROBOCON_BUILD_JOBS=1 ./tools/robocon build
source tools/env.bash
./tools/robocon prepare-wuer
./tools/robocon check
./tools/robocon test
rosdep check --from-paths src --ignore-src --rosdistro humble
```

build 将 Livox SDK 安装到 deps，再构建所有 ROS 包；不安装系统软件、不修改代理或全局环境。低内存环境使用单编译任务。新终端加载 `tools/env.bash`；也可用 `./tools/robocon exec COMMAND ...`。迁移工作区后重新构建，不复用旧 build/install。

目前 rosdep 尚报告 `python3-websockets`、`ros-humble-topic-tools`、`ros-humble-tf-transformations` 和 `ros-humble-ament-cmake-clang-format` 缺失；视觉还缺 PyTorch/Ultralytics 和已验证的模型权重。详见 [依赖说明](docs/dependencies.md)。本次未安装这些依赖，也未修改系统。

## 配置工作流

- MID360：`src/robocon_bringup/config/hardware/`；FAST-LIO：bringup 的 `config/localization/mid360.yaml`；BR 底盘：`src/chassis_driver_BR/config/chassis_driver.yaml`。
- Wuer 参数模板：`src/wuer_rc/wuer_config/config/`。`prepare-wuer` 通过 ament 定位模板，首次复制到 `runtime/wuer/config/`；GUI 只写运行副本。模板更新后人工比较并迁移运行配置，初始化命令不会覆盖现场修改。
- 主 Nav2 参数：`src/wuer_rc/robot_navigation2/config/nav2_params.yaml`；FAST-LIO 参数独立位于 robocon_nav。二者已统一 TF/里程计接口，障碍输入与 footprint/控制参数仍不同，均待实车核验。
- R2027 模型：`src/simulation/robocon_gazebo/models/`；母版与编辑工具在 `tools/simulation/`。编辑器备份写入 `runtime/simulation/`。

旧任务点位、方块布局和 target_offset 已清空，mapper 分组暂时关闭。相机、MID360/底盘外参仍需在当前机器人核实；算法代码保留，但任务场地必须重新标定。不得将旧地图历史对齐重新套到新场地。

## 已验证：仅启动 R2027 场地

```bash
# 自动验证：域 163、Gazebo 端口 11347、暂停、无 GUI、无机器人
./tools/robocon exec python3 -B tools/offline_sim_smoke.py

# 日常手工查看；该场地无机器人验证已通过，桌面 GUI 未实测
ros2 launch robocon_gazebo robocon_gazebo.launch.py gui:=false paused:=true
```

默认图形入口会打开摆放窗口并生成天空块；运行方式、编辑工具和仿真机器人边界见 [simulation.md](docs/simulation.md)。不运行旧输入的环境清理脚本。

## 启动入口及验证边界

以下包名均为 `robocon_bringup`，除非另有标注。`--show-args` 可查看参数而不启动节点。

| 入口 | 用途 |
| --- | --- |
| `wuer_backend.launch.py` | node_server；默认 init_groups=[]、gui=false。分组服务可启动硬件，不能当作无害测试工具 |
| `navigation.launch.py` | 主导航，采用新增 robot_navigation2 参数；要求 map:=...，autostart=false |
| `map.launch.py` | 加载显式指定的新二维地图，可选 RViz |
| `fast_lio_navigation.launch.py` | 三 LIO 共用点云 Nav2；需要新地图及全局定位，无历史静态对齐 |
| `navigation_mid360.launch.py` | 三 LIO 互斥选择，共用外参、裁剪与可选 Nav2；enable_driver 默认 true |
| `lidar.launch.py` | MID360，会访问硬件 |
| `mapping.launch.py` | MID360 + FAST-LIO；start_lidar=false 时只消费外部测量 |
| `chassis.launch.py` | BR USB CDC 底盘，会访问硬件；dry_run:=true 禁止串口访问 |
| `bringup.launch.py` | 统一三算法组合；start_navigation=false、start_chassis=false，默认仍会启动雷达 |

### 硬件入口（仅静态检查和编译，未实机验证）

获得本次现场硬件许可并核对急停、固件、网络和外参后，才可执行：

```bash
ros2 launch robocon_bringup mapping.launch.py
# PointCloud2 输入时，两端类型必须配对：
ros2 launch robocon_bringup mapping.launch.py lidar_format:=pointcloud2
ros2 launch robocon_bringup chassis.launch.py
# Wuer 后端仍可启动视觉/控制参考节点，旧硬件分组已清空：
ros2 launch robocon_bringup wuer_backend.launch.py
```

MID360 默认历史 IP 为主机 192.168.1.5、雷达 192.168.1.168；BR 底盘默认 /dev/ttyACM0、50 Hz（CDC 保留 115200 参数）。必须根据当前硬件核对，不自动更改网络。MID360 的全局重定位仍未实现。`gui:=true` 需要先补齐 websockets。

### 新地图与导航（二维地图尚待生成）

R2027 世界文件不能直接作为 `nav2_map_server` 的 YAML 输入。需要后续在新场地上完成传感器/SLAM 接入或可信地图生成，记录世界坐标、分辨率和定位方式。原仿真机器人没有已验证的导航传感器链，本次不伪造二维地图或零 TF。

当新地图和定位链具备后，入口形式为：

```bash
ros2 launch robocon_bringup navigation.launch.py map:=/绝对路径/r2027_map.yaml
# 在独立离线环境检查，不激活 Nav2 控制器：
./tools/robocon exec python3 -B tools/offline_smoke.py \
  --profile wuer --map /绝对路径/r2027_map.yaml
```

这些是待新地图具备后的接口用法，当前不宣称整条导航链验收通过。PCD 工具需显式 `pcd_file:=...`；它发布 OccupancyGrid，不直接写 PGM，可另用 Nav2 map_saver_cli 保存。原旧地图已删除，不能再复现旧尺寸/旧对齐测试。

### 底盘控制边界

BR `/cmd_vel` 的 angular.z 是角速度，线速度通道仍需核实 swap_xy/invert 与实车坐标。尚未完成轴标定、命令仲裁、暂停/恢复和整机验收，**不直接把导航输出接到底盘**。BR 5 字节应答不是里程计。Wuer 上层仍保留旧 ToSTM32/FromSTM32 消息，但旧串口驱动已删除，不能当成 BR 的机构控制接口。仿真麦轮模型也不是 BR 实机标定结果。

## 常用只读检查

```bash
ros2 pkg prefix robot_navigation2
ros2 pkg prefix robocon_gazebo
ros2 launch robocon_bringup navigation.launch.py --show-args
ros2 node list
ros2 topic list -t
ros2 topic info /cmd_vel --verbose
ros2 topic echo /diagnostics --once
ros2 topic echo /joint_states --once
ros2 topic echo /Odometry --once
```

| 接口 | 语义 |
| --- | --- |
| /livox/lidar、/livox/imu | MID360 测量 |
| /Odometry、odom→base_link | 实测标定开启后的统一位姿；twist 仍须实测验收 |
| /map | OccupancyGrid；现在没有默认旧地图 |
| /task/field_map | Wuer MapArea2 任务场地输入，已与 /map 分开 |
| /nav_cmd_vel | Wuer Nav2 输出；目前隔离，不接 BR |
| /navigation/cmd_vel | 三 LIO 共用点云 Nav2 输出，隔离于底盘 |
| /bridge/stm32 | 保留的 Wuer 上层消息；旧串口接收节点已移除 |
| /cmd_vel | BR 三通道速度输入，轴映射待验证；实机与仿真隔离运行域 |

## 长期维护操作流

1. 用 Git 查看差异，按模块修改源码。保留原包名，直接依赖写进 package.xml，资源通过 ament 定位。
2. 参数模板与运行副本分开；新地图必须记录 R2027 来源、变换和生成命令。新功能有实际实现后再建包。
3. build → check → test。完整测试目前仍有历史 lint 失败，应查看具体结果；不得把未执行的手工测试算作通过。
4. 仿真资源修改后运行 offline_sim_smoke；地图/导航修改在新地图具备后运行 offline_smoke。真实运动另行获得授权。
5. 更新 README、ARCHITECTURE 和验证记录，审核 `git diff` 后再提交。不要提交 runtime/deps/backups/build/install/log。

## 常见问题

| 问题 | 排查 |
| --- | --- |
| 导航提示 Provide map | 旧地图已移除；先生成并显式指定 R2027 的二维地图 |
| 找不到包/加载了旧工作区 | 新终端 source tools/env.bash；检查 ros2 pkg prefix |
| Wuer 配置不存在 | 完成 build 后运行 tools/robocon prepare-wuer |
| GUI/视觉导入失败 | 检查 websockets/torch/ultralytics 和本地权重；不要混用原 Pixi Python |
| Gazebo 找不到模型 | build 后 check；默认场地只从新 robocon_gazebo 安装资源解析 |
| Nav2 已配置但不移动 | autostart 默认 false；地图/TF/控制适配仍须验证，不能直接接真实 /cmd_vel |
| 编译进程被 killed | 使用 ROBOCON_BUILD_JOBS=1，检查内存 |
| 测试不全绿 | 分清功能契约测试和导入的格式/版权/XML schema 检查，见 validation.md |

## 版本与清理状态

此前三份 tar 备份、旧底盘隔离副本、archive 历史归档及旧 RViz 参考副本已按用户要求删除，合计约 1.22 GiB；没有另建备份。清单见 [development_cleanup.json](docs/development_cleanup.json)。旧来源哈希和迁移记录继续保留为工程证据，但不是可恢复文件。

当前 Git 尚无首个提交，已有暂存/未暂存改动需要由项目负责人审查并建立正式开发基线；具体流程见 [开发手册](docs/development.md)。本次不重置暂存区、不创建提交或推送。保留必要构建/运行目录，尤其 runtime 中可能有独有现场配置，不能整目录当垃圾删除。

当前源码没有嵌套 Git。第三方来源和原许可证边界见 [third_party.md](docs/third_party.md)。
