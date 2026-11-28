> 当前恢复状态（2026-11-23）：文中历史 tar 备份均已按用户明确要求删除；备份名和 SHA256 仅用于来源追踪，不代表可恢复。正式源码中的原生许可证与署名继续保留。

# 第三方来源与项目改动

| 组件 | 来源 | 原始 commit |
| --- | --- | --- |
| FAST-LIO ROS 2 | https://github.com/Ericsii/FAST_LIO_ROS2 | `2fffc570a25d0df172720bac034fbdb6a13d2162` |
| ikd-Tree | FAST-LIO 原子模块 | `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4` |
| Livox ROS Driver2 | https://github.com/Livox-SDK/livox_ros_driver2 | `21445540f0d100dc86a7e6df312dd70bbdb4afdf` |
| Livox-SDK2 | https://github.com/Livox-SDK/Livox-SDK2 | `c0796f04c143143899c87a773d9f6b7136453c0b` |

原仓库完整 .git、暂存区与未提交修改曾保存在重构前 tar.gz；该文件现已删除，当前仅保留已导入的源码内容与来源记录。活动工程使用根 Git 管理精简源码快照，不含嵌套仓库或 gitlink。

重构前本地修改：Livox MID360 IP 改为 192.168.1.168；其 msg launch 的 xfer_format 改为 0；FAST-LIO 包内 mid360.yaml 的 lidar_type 改为 4。原 bringup 仍使用 CustomMsg / lidar_type=1。现在 IP 统一在硬件 JSON 中，两种格式通过 launch 参数联动，不丢失另一种输入能力。

项目修改：

- FAST-LIO：简化 C++17 构建，去除未使用 Python 绘图库耦合，补直接依赖；输出路径参数化，诊断日志按需打开并检查句柄；地图服务拒绝空地图/覆盖已有文件并报告写入失败。移除已被注释停用的自动累积/退出保存逻辑，没有更改滤波与配准算法。
- Livox ROS 驱动：只保留当前 ROS 2 构建入口，明确 SDK 查找；消息和核心驱动实现保留。
- 上游演示素材、ROS 1 launch、非当前硬件的配置示例移出活动源码；此前备份现已删除；如需这些原生上游材料，只能重新核对固定来源获取，不能承诺恢复本地历史版本。
- Livox-SDK2：保留原生源码、头文件、样例和许可证；移出旧 build/.git，改为项目内构建与安装，未改 SDK 实现。

升级时比较新版本与上述基线，逐项移植本地修改，执行构建、静态、契约和离线检查，最后单独安排真实硬件回归。

## 许可证记录

原 LICENSE 和各源码的版权声明、RapidJSON 许可证均保留。FAST-LIO 原 package.xml 写 BSD，而原根 LICENSE 是 GPL v2，源码还包含不同作者的声明；本次没有擅自统一或替换许可证。自研 bringup 原有许可占位尚待项目所有者确定。对外分发前核对这些声明，不因目录精简推断新的授权。

## 2026-11-23 新输入

- `src/wuer_rc`：来自用户提供的 wuer_rc_source_20261013，原根 LICENSE 为 Apache-2.0，复制保留在 src/wuer_rc/LICENSE；各包自己的许可声明仍原样保留，不用根 LICENSE 自动覆盖 TODO 声明。没有可核实的上游提交号，以备份哈希和 wuer_import_manifest.json 固定输入。
- `src/simulation/{robocon_gazebo,r2027_robot_description}` 和 `tools/simulation`：来自 r2027_gazebo_model_copy。原 Git HEAD 为 2149b14a659bb6456a652bb87d400bba754b5e69，但用户有未提交修改，接收的是完整工作目录内容，绝非仅 HEAD。原 Git 历史与修改曾存于 tar；该 tar 现已删除，接收的当前源码修改仍保留，不引入嵌套 Git。原包声明 Apache-2.0，源仓库没有根 LICENSE；场地模型上游署名保留在原 README，发布许可边界仍由项目所有者确认。
- 仿真适配补丁：修正 CMake/编辑器/生成工具路径；统一 env/build 工具；编辑器备份转 runtime/simulation；默认模型搜索限制在新安装资源；不自动修改代理；将原有布局测试接入 CTest。没有重新生成或改变用户提供的碰撞模型/视觉网格，没有运行机器人。

已删除的历史备份 SHA256：b76a62ac7c707f68686244cd0f6744f3ae4b3d956957d2fc90400b4532b65915。文件删除和来源证据见 r2027_map_reset.json、r2027_import_manifest.json。


## 2026-11-24 BR 基线变更

- 用户新增 `src/chassis_driver_BR`（原清单声明 MIT，未改许可）；保留包名和来源结构。补丁：统一入口改用 BR；原生 launch 通过 ament 加载 YAML 并支持显式覆盖；C++ 应答尾按 README/探针修正为 0A 0D；增加纯协议测试。未核验外部固件。
- `src/vendor/odin_ros_driver` 源码及预编译 SDK 已按新 MID360 基线删除，不再是保留的第三方依赖；删除清单见 br_cleanup_manifest.json。FAST-LIO、Livox 和 Livox-SDK2 本轮未改。
- Wuer 输入移除旧 stm32 串口包、Odin 专用外参脚本和投影复件入口；通用点云投影改为显式输入、坐标及高度，无静态 TF；裁剪工具去掉 Odin 默认值；旧 core/state/external 分组停用。上层消息与算法原许可保留。
- Point-LIO、Super-LIO 未下载、未安装，待确认上游与版本后追加来源记录。

## 2026-11-28 Super-LIO MID360 接口适配

- 输入为工作区已有 `src/vendor/super_lio/{basic,super_lio}` 源码；本轮没有下载源码。目录没有嵌套 Git，上游 URL/commit 尚无可核实记录，不能将其声明为已固定的上游版本。原 `package.xml` 的 GPLv3 声明和源码署名保持不变。上方“未下载、未安装”是 2026-11-24 的历史状态。
- 仅修改 `super_lio` 算法包及工作区说明；同级 `basic` 内容以修改前后 SHA256 清单核对。会话开始时 `COLCON_IGNORE` 已被删除，该既有改动保留。
- 输入资源目录已仅含 `config/livox_360.yaml`、`launch/Livox_mid360.py`、`rviz/lio.rviz`，本轮未删除源码/配置资源，也没有创建备份。保留 relocation 源码和编译目标，没有恢复重定位配置或旧地图。
- 主输出改为 `/Odometry`（`odom → base_link`）、`/cloud_registered`（`odom`），新增 `/cloud_registered_body`（`base_link`）。建图和重定位的 Output 均受 `lio.output.plan_env_body` 控制，直接发布已有 IMU 系全分辨率去畸变点云，不重复应用雷达外参，不受世界点云显示/降频开关影响。Path、辅助世界系输出和 RViz 同步使用 odom；Path 中每个 PoseStamped 补齐 header。
- 主 Odometry 设置 child_frame_id 后，将世界系线速度旋转到 base_link，以符合 ROS Odometry 的 twist 语义；本次未增加角速度或协方差估计。
- MID360 盲区/量程/抽点率改为 0.5 m / 40 m / 2，点云与哈希地图体素均为 0.25 m，保留指定 Livox 内部雷达到 IMU 外参；关闭 MAVROS 输出，开启机体系点云。启动参数增加 config_file 与 use_sim_time，后者同时传给算法和 RViz。
- `base_link` 在本接口中定义为算法 IMU 坐标系，不代表已测得 IMU 与实体底盘中心重合。未修改 FAST-LIO/Point-LIO；现有 FAST-LIO 仍使用 camera_init/body，Point-LIO 仍有独立帧参数和 body 点云帧，因此仅能声明三项主话题名称对齐，不能声明三算法 TF 已完全统一。整机外参、全局定位和导航验收仍待完成。

## 2026-11-28 三算法统一入口与 MID360 CustomMsg 修复

- 本轮输入是现有源码，未下载或更新第三方仓库。Point-LIO 来源 URL/commit 尚无法核实；保留原许可及署名，不假定其 BSD 清单能覆盖根 LICENSE 的差异。
- FAST-LIO：世界帧改为 odom，机体帧参数化（原生 base_link、统一入口 mid360_imu）；CustomMsg/IMU 订阅改为 SensorDataQoS 兼容 bag；Odometry 使用当前周期协方差并将线速度转到子坐标系。未改滤波器/匹配流程。
- Point-LIO：恢复被注释的 Livox CustomMsg 订阅与缓存入口，补直接依赖；预处理过滤 line/tag/非有限点/盲区，将真实 offset_time 从 ns 转 ms，移除旧注释实现中的时间夹限假设。输出 /Odometry、odom 及可配置机体帧，统一机体云帧；线速度转到子坐标系。运行日志和地图输出改到 output_dir，默认不创建源码运行文件。新增 CustomMsg 输入契约测试；C++17 用于 filesystem。launch 补 use_sim_time/config_file/body_frame，RViz 使用 odom。
- Super-LIO：只在 super_lio 包增加 body_frame 参数及 launch 转发/显式布尔 use_sim_time；`src/vendor/super_lio/basic` 不修改。原已对齐话题不变，统一入口通过 scoped remap 将原始估计送共用安装外参适配层，算法内部不重复做底盘安装补偿。
- Livox 驱动、SDK 和 basic 源码不修改。主工程新统一入口固定 xfer_format=1；既有独立 FAST-LIO 的 PointCloud2 显式选项仍保留。
- 原生单独算法的 base_link 默认仍指 IMU 原点；实车底盘使用统一入口和真实安装配置。用户确认尚无安装测量值，默认不发布安装零 TF，未标定时不发布冒充底盘中心的里程计/机体云。
