# BR / MID360 基线与迁移路线

更新：2026-11-24。依据用户新增 BR 驱动、赛事 PDF，以及“清理旧比赛底层驱动”的明确指示。本文区分已完成修改与计划，不表示实机验收。

## 输入与规则依据

- 底盘：`src/chassis_driver_BR/`，保留原生包名；ROS 对大写包名的命名警告不作为改名理由。
- 规则：根目录 `第二十六届全国大学生机器人大赛女娲补天竞技赛规则V3-征求意见稿(2).pdf`，33 页。SHA256：`05cad45fd84dc63f235a65e1674390805a64a677ed1994a06e5682633e72ff17`。这是征求意见稿，后续应对照正式规则及答疑更新。
- 场地仍只来自 R2027 输入。仿真模型能加载不等于与这份 V3 规则逐尺寸一致；本次未修改模型，也未完成几何对照。

下表页码为 PDF 阅读器页序，括号中为条款：

| 依据 | 对软件的影响 |
| --- | --- |
| 第 12 页（2.9）、第 26 页（11.3）BR 全自动 | 定位、导航、任务在车载端独立运行；开发 GUI 不等于正式比赛控制方式 |
| 第 15 页（3.2）、第 19 页（4.3）运行区域 | BR 经坡道/阶梯与传递区进入 L1；进入后不能随意返回地面。区域检查需考虑整机垂直投影，不能只检查底盘中心点 |
| 第 13 页（2.14–2.16）L1 高 0.6 m，L2 高 0.9 m，L1 到 L2 无阶梯 | 单层二维地图不能完整表达台阶、平台边缘和通行能力；需按实际机械能力规划分层定位/通行约束，不把落差当可通行空间 |
| 第 14、16 页（2.19、3.5）建塔处 0.5 m × 0.5 m | 后续需导航到达与末端精对位分层；规则没有直接给 Nav2 到点误差指标，应由机械组给出允差 |
| 第 19、20 页（4.2.2、4.6.1）180 秒、结束停止 | 未来任务状态机需要比赛计时、停止和恢复边界 |
| 第 27 页（11.4）远程暂停/恢复 | 需覆盖所有作动器，且依裁判许可使用；不是底盘 cmd_vel 超时就能满足 |
| 第 27 页（11.11）TR/BR 不得通信，外部信息仅限规定例外 | 不预设 TR 向 BR 传任务/目标；定点序列由车载任务执行。人工 RViz 发目标仅适用于开发测试，不是比赛方案 |
| 第 28 页（11.18、12.2）启动开关、实体有线急停 | 启动、远程暂停/恢复、实体有线急停是不同接口，需与电控共同定义 |
| 第 28 页（13.2）一般制造公差 ±5% | 仿真标称尺寸不能直接作为精确现场标定 |

定点导航按用户要求暂不实现。这里只记录未来接口约束，没有生成路点、发送目标或新增任务包。

## 底层价值评估与实际清理

| 内容 | 处理及依赖证据 |
| --- | --- |
| `src/chassis_driver_BR` | 当前唯一底盘驱动，保留并接入统一 chassis 入口 |
| `src/pc_chassis_driver` | 删除。旧四舵轮、55B 反馈、angular.z 为舵角；唯一工程启动入口 chassis.launch.py 和 bringup 清单依赖已改为 BR |
| `src/vendor/odin_ros_driver` | 删除。用户确认本车全部用 MID360；移除 Wuer external 启动项及 prepare-wuer 初始化。无保留包的清单依赖该包 |
| `src/wuer_rc/main/stm32` | 删除。33B 下行/13B 上行为旧固件协议；没有包声明依赖 stm32。Wuer 分组原来启动该节点，已移除 |
| 旧 chassis.yaml、Odin 专用外参计算脚本、复件投影 launch | 删除。旧车辆几何、标定和重复入口不得影响 BR |
| `runtime/odin` | 删除前逐文件核对：4 个文件均与旧源码模板逐字相同，无独有测量或标定副本 |
| 旧包 build/install 与受影响安装缓存 | 删除，防止已删驱动仍在 ament 索引或二进制目录中；保留包重建 |
| Wuer bridge、main_node、消息、GUI、视觉、Nav2 | 保留待适配。仍有对 `/stm32` 和 ToSTM32/FromSTM32 的上层语义依赖；并非可直接用于 BR 的完整任务系统。core/state/external/mapper 分组为空，源码模板与当前运行配置同步 |
| cloud_crop_filter、pointcloud_to_laserscan | 保留通用算法；移除 Odin 默认话题和固有 TF。前者要求 cloud_in/robot_frame，后者要求 cloud_in/target_frame/min_height/max_height；没有自动生成外参 |
| FAST-LIO、Livox、地图工具、R2027 | 保留；不因来自旧项目就删掉通用能力 |

逐文件路径、哈希、生成产物范围见 [br_cleanup_manifest.json](br_cleanup_manifest.json)。未建立新备份；哈希清单不是可恢复副本。没有更改 Git 暂存区。历史迁移文档中的旧来源只作为追溯证据。

## BR 驱动接入与缺口

统一入口 `ros2 launch robocon_bringup chassis.launch.py` 现在包含 BR 原生 launch。默认会访问真实 USB CDC，未在本次执行。参数唯一来源为 `src/chassis_driver_BR/config/chassis_driver.yaml`；支持 chassis_params 和显式 device/dry_run/swap_xy/invert_x/y/z 覆盖，未填写的覆盖项保留 YAML 值。不要编辑 install。

源码确认：10B 速度帧，3 个 int16 小端通道 ×1000，angular.z 为角速度；默认 ttyACM0、50 Hz、命令超时 0.2 s；5B 应答只有状态，不含轮速/位姿，没有轮式 odom。现有 driver 不实现全机器人暂停/恢复、夹爪或举升控制。原 README 引述的固件不在本工作区，MODE_PC、下位机 100 ms 超时及轴映射仍需电控核实。

本次修正：

1. C++ 原应答解析误用发送尾 `0D 0A`；按随附 README 和 Python 探针统一为接收尾 `0A 0D`，增加纯 C++ 协议回归，不打开串口。真实固件抓包仍待验证。
2. 原生 launch 原本不加载 YAML；现在通过 ament 加载，空覆盖项不覆盖 YAML 标定。
3. 新增入口/资源检查，确认旧包不可发现、旧分组不再拉起驱动、点云投影不发布伪造静态 TF。

`/chassis_tx_frame` 表示组出的待发帧，即使串口未打开也可能发布；成功写入数看 diagnostics 的 tx_frames，有回包也不等于实际运动。swap_xy/invert 默认值不是已验收的 ROS 车体轴映射。现阶段仍不把 Nav2 输出直接连 `/cmd_vel`；还缺轴标定、限速、命令仲裁、暂停/恢复与整机验收。无效参数、串口分帧/重连、应答门控等需继续增加离线行为测试，不把本次帧尾测试当成完整通信测试。

## Odin 到 MID360：替换的是能力链

当前已有：MID360 → livox_ros_driver2 → FAST-LIO → `/Odometry`、`camera_init -> body`、`/cloud_registered`（世界系）或 `/cloud_registered_body`（body 系）。MID360 是传感器，FAST-LIO / Point-LIO / Super-LIO 是估计算法；它们都不能仅靠名称替换成为完整全局定位与导航。

迁移还需逐项解决：

- 时间同步、每点时间字段、IMU 单位/轴、雷达-IMU 外参。不可直接混用 CustomMsg 与 PointCloud2 的配置。
- body 到 base_link 的实测刚体变换；camera_init 不应伪装成全局地图坐标。
- 地图重定位和重试后的坐标恢复。FAST-LIO 已有建图/里程计代码，但没有完整全局重定位。
- 标准导航里程计与 twist/covariance：FAST-LIO 当前 `/Odometry` 没有完整速度反馈；BR 无轮式里程计。需明确速度估计来源与有效性。
- 当前点云到障碍物/scan 的坐标、高度与地面处理，尤其坡道和 L1/L2。不能把积累地图中的旧障碍当实时观测，也不能移用 Odin 的 -0.078 m、180° 外参。
- 新二维地图、分层场地约束、BR footprint 与全向控制参数。Wuer Nav2 通用架构可复用，参数和旧任务几何不可直接沿用。

`navigation.launch.py` 仍是 Wuer Nav2 参数入口，**不是已经完成 MID360 适配的导航栈**。`fast_lio_navigation.launch.py` 是独立配置，两套不能同域同时启动同名节点。

## FAST-LIO / Point-LIO / Super-LIO 工作路线

| 方案 | 当前事实 | 接入验收 |
| --- | --- | --- |
| FAST-LIO | 有源码和 MID360 参数，可构建；此前有无测量离线检查，尚无本次真雷达精度证据 | 先录制统一 MID360+IMU 数据，测时间、丢帧、轨迹、漂移、CPU/内存、保存地图与重试初始化 |
| Point-LIO | src 中没有该实现，未集成 | 确认上游仓库与 ROS 2 分支、固定 commit/许可证，再核对 Humble、CustomMsg/每点时间、IMU 高频处理、外参和输出语义 |
| Super-LIO | src 中没有该实现，未集成；具体上游/版本尚未确定 | 先确认团队所指的项目，再验证 ROS 2/MID360 支持和本机资源，不将同名仓库视为同一算法 |

建议先稳定 FAST-LIO 基线，再接 Point-LIO、Super-LIO。将实际引入源码放 src/vendor，来源/补丁记 third_party.md；算法参数按实际需要归入 bringup/config/localization，保留 mid360.yaml 原名。每种估计器独立 launch，统一外层接口；同一次回放只启用一个对外发布 TF 的估计器，或用完全隔离的域作对比。当前不建空包、不下载不确定来源、不宣称三算法已支持。

团队接口先约定：输入 topic/type/QoS/时间单位、坐标系、输出 topic/TF/速度有效性、初始化/重置语义、记录格式、误差与延迟指标。定点导航由后续负责同学消费稳定定位与底盘接口；任务层控制区域权限和动作顺序，不写进底层串口驱动。

## 开发顺序与验证

1. 审核本轮删除清单和 BR 协议修正，电控确认真实固件、轴映射、启动/暂停/恢复/急停与机构接口。
2. 用纯函数/假串口完善协议测试，再在单独获准的硬件阶段标定轴向。软件测试不可替代实车确认。
3. 固定 MID360 外参和时间配置，用同一份新采集 bag 建立 FAST-LIO 基准。Point-LIO、Super-LIO 依次接入评测。
4. 完成全局定位、速度估计、点云处理与新地图后再对接 Nav2。场地几何逐项与规则核验，处理多层与边缘。
5. 团队确认任务分工后实现定点导航/对位/重试；此前不恢复旧点位、不启动旧 Wuer 任务状态机。

日常命令沿用 `tools/robocon build/check/test`，详见 [development.md](development.md)。本轮结果见 [validation.md](validation.md)。没有启动雷达、底盘、SDK 示例，没有发布速度或目标，没有修改系统环境。
