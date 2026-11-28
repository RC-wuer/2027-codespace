# 当前验证：2026-11-28 三 LIO 统一 MID360 入口

本节为当前结果，覆盖下方此前“尚未接入统一 bringup”的历史状态。完整迁移清单、包路径、
实车/离线 bag 命令和边界见 [验收报告](lio_migration_report.md)。没有启动真实硬件、RViz、
Nav2 控制器或机器人，没有回放 bag、发布速度/导航目标。未修改 super_lio/basic 的 12 个文件。

| 检查 | 实际结果 |
| --- | --- |
| 用户指定全量 colcon build | **31 包通过、0 编译错误**；runtime/lio_migration/requested_build_final.log |
| tools/robocon build | **31 包通过**；robocon_build.log；裁剪安装布局修复后另有定向入口复验成功 |
| tools/robocon check | **31 包、156 项资源，PASS**；check_final.log |
| tools/robocon test | 31 包执行完成；汇总 **192 条记录、0 errors、62 failures、27 skipped**，命令因测试汇总失败返回 1。62 项仍为历史 lint/格式/版权/XML 等问题，不能称为全绿 |
| 本轮相关功能测试 | 原资源契约 15 项 + 新接口/非零安装外参/混合字段裁剪测试 10 项全部通过；Point-LIO CustomMsg 过滤/时间单位/空输入 C++ 测试 1 项通过 |
| launch 参数只读检查 | 统一入口及 FAST/Point/Super 原生入口 --show-args 均通过；默认 use_sim_time=false、rviz=true |
| 三模式真实空载启动 | tools/offline_smoke.py --profile lio，域 163、驱动关闭、仿真时钟、无 RViz；三个模式各等待约 3 秒，节点/话题类型/单一输出发布者/时钟参数检查均 PASS |
| 输出隔离与收尾 | 每次 /cmd_vel、雷达/IMU 输入及 /tf_static 发布者为 0；最终三个模式 exit 0、无强杀、无残留；smoke/result.json |
| Odin 与 basic 审计 | grep 子串命中 342 行，仅防回归测试含旧驱动名称，其余为 encoding 等；无有效旧驱动/配置。basic 12 个文件 SHA256 与本轮前一致 |

首轮空载发现 cloud_crop_filter 可执行脚本错误安装到 bin，已补标准 setup.cfg 的 libexec
路径并重建。异常启动遗留的本次适配器进程已清理，工具加入自身进程组的失败收尾，
最终复验全部正常退出。首次证据与最终成功日志分别保留于 runtime/lio_migration。

用户确认没有实测安装偏置，mid360_mounting.yaml 的 enabled 默认 false。不发布假定零安装
TF；原始 IMU 估计在 /lio/raw，未标定时不发布底盘中心 /Odometry、机体点云或动态 TF。
世界云可用不代表底盘导航可用；公共发布端点存在不等于有估计数据。几何转换只做了合成
数值的单元验证，实际点云内容/TF、bag 时间同步、精度、安装外参及导航闭环尚未验证。
新二维地图和 map→odom 定位仍需真实输入，BR 速度链仍隔离，没有执行 git commit。

---

# 当前验证：2026-11-28 Super-LIO MID360 接口

本轮仅修改 `src/vendor/super_lio/super_lio` 的 7 个源码/资源文件及工作区文档，同级 `basic` 的 12 个文件修改前后 SHA256 完全一致。没有启动雷达、底盘、SDK 示例、RViz、算法节点或回放 bag，没有发布速度/导航目标；没有执行整机离线集成或实机验证。

| 检查 | 本轮实际结果 |
| --- | --- |
| 用户指定编译 | `MAKEFLAGS="-j2" colcon build --packages-up-to super_lio --executor sequential --event-handlers console_direct+ status- --cmake-args -DCMAKE_BUILD_TYPE=Release`：**3 包通过**（basic、livox_ros_driver2、super_lio），包括 super_lio_node 和 relocation_node；`runtime/super_lio_requested_build.log` |
| 统一构建 | `MAKEFLAGS="-j2" ROBOCON_BUILD_JOBS=2 tools/robocon build --packages-up-to super_lio --event-handlers console_direct+ status-`：最终 **3 包通过**；`runtime/super_lio_robocon_build_retry.log` |
| 工作区静态/安装资源检查 | `tools/robocon check`：**通过，31 个源码包、151 项可解析资源**；不代表构建过全部 31 包；`runtime/super_lio_workspace_check.log` |
| MID360 资源与参数核对 | 三个资源目录各只含指定文件；11 项指定 YAML 值、RViz odom 和主话题、Python 语法均通过；`runtime/super_lio_static_audit.log` |
| 启动参数只读检查 | 安装入口 `ros2 launch super_lio Livox_mid360.py --show-args` 通过，默认 config_file 指向 ament share 下 livox_360.yaml；`runtime/super_lio_launch_args.log` |
| Launch 参数求值 | use_sim_time=false/true 均以 bool 传给两个 Node，config_file 显式覆盖和 rviz=false 生效；仅求值，不执行 Node；`runtime/super_lio_launch_audit.log` |
| 包测试入口 | `tools/robocon test --packages-select super_lio` 命令成功，**0 tests**：原包没有注册自动测试，不能称为算法测试通过；`runtime/super_lio_workspace_test.log` |
| 实际点云、TF 与导航 | 未用测量数据运行，未验证配准精度、机体外参、bag 时钟同步、全局定位或导航闭环 |

统一构建首次失败原因是普通安装切换到 `--symlink-install` 后，`build/super_lio/ament_cmake_python/super_lio/super_lio` 为旧复制目录，阻止 CMake 创建软链接。逐文件确认其 13 个文件与 `build/super_lio/rosidl_generator_py/super_lio` 相同后，仅移除该可再生成目录并重建成功。没有编辑 install 副本、清理历史备份或修改 basic。首次失败日志保留在 `runtime/super_lio_robocon_build.log`。

坐标核对：`Propagation_Undistort()` 计算 `R_endᵀ × (R_i × (R_LI × p_lidar + t_LI) + p_i − p_end)`，输出到 `scan_undistort_full_`，因此它已处于帧末 IMU 系，`ds_undistort_` 只是其降采样。建图与继承同一去畸变实现的 relocation 均直接发布全分辨率云到 /cloud_registered_body，时间为 state.timestamp；不会重复应用 g_lidar_imu。机体系发布位于世界地图显示和降频判断之前。主 Odometry 的线速度由世界系旋转到子坐标系，角速度/协方差没有新增估计。

接口限制：Super-LIO 此次按明确要求使用 odom→base_link，base_link 在代码中是 IMU 坐标系；指定的 Livox 雷达/IMU 外参不是 IMU/底盘中心的实测外参。FAST-LIO 仍使用 camera_init→body，Point-LIO 仍有独立帧参数和 body 点云帧；本轮未改这两个包，不能宣称三算法 TF/启动参数已完全一致，也没有接入统一 bringup/Nav2。三者不能同时发布公共输出话题。

环境原有 `install/fast_lio/share/fast_lio/local_setup.bash` 缺失提示仍存在；本轮所列命令完成，不代表 FAST-LIO 安装已恢复。保留 SDK RapidJSON 等编译警告。全量历史 lint 失败仍见下方记录，本轮没有重跑全量测试，也未将定向 0 tests 结果用于覆盖历史失败。

---

# 当前验证：2026-11-24 BR / MID360 底层切换

本节覆盖下方历史状态。用户已明确要求评估并清理旧底层；已移除 pc_chassis_driver、odin_ros_driver、旧 stm32 串口包及相应 build/install，统一底盘入口改为 chassis_driver_BR。没有备份恢复保证，逐文件删除证据见 [br_cleanup_manifest.json](br_cleanup_manifest.json)。

| 检查 | 本轮实际结果 |
| --- | --- |
| 新输入初始构建 | 31 包通过，包含尚未清理的旧驱动；runtime/br_baseline_build.log |
| 清理后完整构建 | **28 包通过**；runtime/br_transition_build.log。保留原生 chassis_driver_BR 包名，存在大写命名规范警告 |
| 静态/资源安装检查 | **通过，142 项资源**；runtime/br_transition_check.log |
| BR 纯 C++ 协议测试 | **1 项通过**；验证合法 55 AA xx 0A 0D、错误尾/头、不完整帧，不创建 ROS 节点、不打开设备 |
| bringup 资源契约 | **15 项通过**；包含 BR YAML/显式覆盖、旧包不可发现、源码与 runtime 旧分组停用、投影需显式输入且无静态 TF |
| 场地布局 CTest | 2 项通过；没有重新启动 Gazebo，场地资源未修改 |
| 统一 chassis launch --show-args | 通过，解析到 BR YAML 和可选覆盖参数；runtime/br_chassis_launch_args.log；未执行 Node |
| 全量 test 与修正后复验 | 全量结果在 runtime/br_transition_test.log；本轮投影入口两处新增 flake8 行长问题已修正，重建并复验该包。最新整体汇总 **180 个记录，0 errors，62 failures，27 skipped**；runtime/br_projection_test.log。记录含 CTest 与 lint 子项，不等于独立功能用例 |
| 旧驱动残留 | 旧包源码/build/install 均不存在，ament 索引中不可发现；当前 launch/配置/prepare-wuer 无旧驱动启动引用 |
| 硬件/运动 | 未启动雷达、底盘、相机、SDK 示例；未发送速度、导航目标；未执行串口探针或 dry_run ROS 节点 |

剩余完整测试失败来自保留源码中的 lint_cmake、uncrustify、cpplint、copyright、flake8 和 XML 检查等；没有关闭检查、批量格式化或改许可证。失败数减少受旧包删除和实际检查结果影响，不代表已解决相同数量的算法缺陷。

BR 应答尾修正依据是输入 README 与 Python 探针的一致协议；下位机固件未提供，未进行真实回包验证。BR 轴标定、全局重定位、完整速度反馈、新二维地图、全机器人暂停/恢复、Point-LIO/Super-LIO 和比赛定点任务均未验收。现有 Wuer main_node/bridge 只作待适配上层源码保留。

复现：`ROBOCON_BUILD_JOBS=1 ./tools/robocon build` → `./tools/robocon check` → `./tools/robocon test`。只检查本轮接口可选 `./tools/robocon test --packages-select chassis_driver_BR robocon_bringup`，但命令末尾仍会汇总整个 build 中的测试结果。

---

> 2026-11-23 后续清理：此前 tar 恢复点及历史归档已按用户明确要求删除，文中备份校验是历史执行事实，不代表备份仍可用。当前目录与工作流见 directory_guide.md、development.md。

## 本次备份清理与开发手册验证

- 删除三份历史 tar、旧底盘隔离副本、无运行引用的 archive 和旧 RViz 参考资料，约 1.22 GiB；没有另建备份。没有修改正式算法实现或当前运行参数。
- `ROBOCON_BUILD_JOBS=1 ./tools/robocon build`：30 包通过；日志 `runtime/development_cleanup_build.log`。
- `./tools/robocon check`：30 包、153 项资源解析检查通过；日志 `runtime/development_cleanup_check.log`。
- `./tools/robocon test`：12 项资源契约与 2 项场地布局通过；整个结果汇总 256 个记录、0 errors、136 failures、29 skipped，仍未全绿。失败为既有 uncrustify/cpplint/copyright/lint_cmake/flake8/xmllint 检查；没有关闭检查或批量格式化源码。日志 `runtime/development_cleanup_test.log`。
- 新手册的相对文档链接、JSON 记录、命令选项和节点可执行名称已检查。本次没有运行硬件、Gazebo、bag、GDB 调试或发送运动命令；操作示例的验证边界在手册内明确说明。

以下是此前整合阶段的验证快照；使用本段的最新测试汇总判断清理后的状态。

# 当前验证：2026-11-23

本次接收 Wuer/底盘和 R2027 新输入。最新场地为 R2027，旧地图已删除。没有启动真实雷达、底盘、相机或 SDK 示例，没有发布速度或导航目标；仅加载暂停且无机器人的 Gazebo 场地。

| 检查 | 实际结果 |
| --- | --- |
| 整合前备份 | 两份新增 tar 均通过 tar --compare，SHA256 见对应迁移文档 |
| 旧地图清理 | 1739 个旧文件哈希记录；旧安装地图目录移除；默认地图和历史固定变换移除；旧任务路点/布局/对齐配置清空 |
| R2027 输入追踪 | 输入全部源码/资源有去向；模型目录文件与用户原输入逐字相同；保留未提交修改 |
| 30 个 ROS 包 + 本地 Livox SDK 构建 | 通过，最新日志 runtime/r2027_build_final.log |
| 静态检查 | 通过，30 包，153 个 Python/XML/JSON/YAML/RViz/场景等资源可解析，已安装资源与源码一致 |
| 13 个主要 launch --show-args | 通过，不执行节点；记录 runtime/r2027_launch_checks.json |
| 仿真 Xacro | planar=true/false 均展开成功；未启动机器人 |
| 资源/接口契约 pytest | 12 项通过，包括新场景资源可解析、旧地图不存在、空地图参数拒绝和控制话题隔离 |
| R2027 布局 CTest | 塔顶规则、地基块布局 2 项通过；未生成 Gazebo 实体 |
| R2027 实际场地加载 | 通过；暂停、gui=false、无机器人，GetEntityState 确认 robocon_ground_full 存在 |
| 输出与收尾 | /cmd_vel 发布者 0；无 r2027_robot；gzserver 正常退出，无遗留测试/硬件进程 |
| 完整 test | **未全通过**。最新汇总 最新汇总为 256 个记录、0 errors、140 failures、29 skipped；包含 CTest 与 lint 子结果，不等于 256 个独立功能用例 |
| rosdep check | **未全满足**：websockets、topic_tools、tf_transformations、ament_cmake_clang_format；具体影响见 dependencies.md |

完整 test 的失败主要为导入 Wuer 代码的 uncrustify/cpplint/lint_cmake、原版权声明及部分远程 package_format3.xsd 获取失败。没有禁用这些检查或重写原许可证来制造通过结果。新增资源契约和场地测试通过，不代表整个历史代码库质量门禁通过。

运行时可选依赖：websockets、torch、ultralytics 未安装；YOLO 权重、Odin 重定位 BIN 和 R2027 二维导航地图未提供。仿真底盘、场地 GUI、硬件测量、导航规划运动、任务动作、视觉效果均未实测。

复现：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build
./tools/robocon check
./tools/robocon test
./tools/robocon exec python3 -B tools/offline_sim_smoke.py
```

场地结果：runtime/validation_r2027/result.json、scene.log。布局测试：build/robocon_gazebo/test_results/。契约测试：build/robocon_bringup/test_results/。首次场地脚本错误地查询 Gazebo Classic 未提供的 GetModelList，改为已提供的 GetEntityState 后通过；查询不存在机器人产生的错误日志属于预期负例。

Wuer 整合中曾用两份旧地图成功验证 Nav2 生命周期，但该验证在后续删除旧地图后不再代表当前资源状态。现有 offline_smoke.py 要求 --map，只有从 R2027 生成新地图后才能重做完整地图/Nav2 离线验证；当前未宣称新场景自主导航通过。

下面是最初重构的历史记录，仅用于追溯；其中旧地图路径、尺寸、历史对齐和原五包范围已经失效。

---

# 历史验证：2026-11-22（资源已被后续 R2027 更新替换）

日期：2026-11-22。环境为本机 Ubuntu 22.04 / ROS 2 Humble；没有启动真实雷达、底盘，没有发送速度命令或导航目标。

| 检查 | 实际结果 |
| --- | --- |
| 完整备份与源文件比较 | tar --compare 成功；SHA256 记录于 refactor.md |
| 清理前隔离内容与备份核对 | 3831 个文件/链接全部匹配，之后移除重复隔离目录 |
| Livox-SDK2 从源码构建 | 通过，安装到项目 deps/livox_sdk2 |
| 五个 ROS 包全量构建 | 通过，第一次干净构建发现 PCL QHULL 依赖问题，修正后全部通过 |
| 更新后 nav/bringup 构建 | 通过 |
| rosdep check | All system dependencies have been satisfied |
| 静态检查 | 五包可识别，25 个 Python/XML/JSON/YAML/RViz 可解析，地图图像存在，安装资源与源码一致 |
| 7 个 launch 的 --show-args | 通过，不启动节点 |
| pytest 资源与接口契约 | 6 个用例通过；colcon 汇总另含 CTest 包装项 |
| 项目环境下 SDK 动态加载 | ldd 指向 ~/robocon_ws/deps/livox_sdk2/lib/liblivox_lidar_sdk_shared.so |
| 离线地图加载 | /map 为 235 × 375，分辨率约 0.05 m |
| Nav2 生命周期配置 | controller/planner/smoother/behavior/bt_navigator/waypoint_follower/velocity_smoother 全部 configure 成功；未激活导航控制 |
| FAST-LIO 无测量启动/退出 | 成功，未创建源码目录日志；未启动 Livox 驱动 |
| 空地图保存 | Trigger 返回失败及 No map points 提示，未生成伪地图 |
| 输出隔离 | /cmd_vel 发布者为 0；/navigation/cmd_vel 发布者为 velocity_smoother |
| 进程收尾 | 最后一次离线检查全部节点正常退出，没有遗留驱动或测试进程 |

复现命令：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build
./tools/robocon check
./tools/robocon test
rosdep check --from-paths src --ignore-src --rosdistro humble
./tools/robocon exec python3 -B tools/offline_smoke.py
```

结果原始文件：`runtime/validation/result.json`、`mapping.log`、`navigation.log`；测试结果位于 `build/robocon_bringup/test_results/`。测试中空地图错误日志是预期的负例。最初一次检查的进程组信号造成重复 SIGINT 日志；测试脚本改为只通知 launch，最终一次全部正常退出。

## 保留的警告与限制

- SDK 内 RapidJSON 的旧 GCC pragma 警告、Livox 驱动未使用变量警告、Boost 旧 bind 占位符提示保留；没有为消除警告大改第三方源码。
- PCL 的可选 pcap 支持警告不影响本次实时点云构建；未验证 pcap 工作流。
- 原生第三方源码存在历史空白格式问题；没有对全部 vendor 文件机械格式化。
- 图形界面 RViz 未实际打开，真实雷达/IMU 数据、配准精度、非空 PCD 保存、Nav2 路径规划控制效果与底盘运动均未验证。
- 底盘源码/串口协议保持原实现；本次只编译，不声称已完成底盘硬件测试。
- 没有全局重定位实现。历史固定变换需要原初始化条件；自定义地图与 metadata 不一致时拒绝套用旧变换。
- body 与底盘中心、实际 footprint、地面处理、动态障碍清除及速度反馈仍需现场确认。
- 导航速度和底盘舵角接口尚未适配。当前隔离是明确的功能边界，不是整机自主运动验收通过。
- 系统原有 /usr/local SDK 未移除；绕过 tools/env.bash 使用旧全局 LD_LIBRARY_PATH，可能仍选中系统版本。因此日常统一使用项目环境。
