# Robocon 实际开发与调试手册

本文以当前 Ubuntu 22.04 / ROS 2 Humble 工作区为准。所有命令默认在 `~/robocon_ws` 的 Bash 中执行。先查看 [目录说明](directory_guide.md) 和 [当前验证记录](validation.md)。

命令分三类：**可直接复现的构建/静态/无机器人场地检查**；**需要新地图或测试数据的离线流程**；**需要明确硬件许可的运行与调试**。本手册中的 GDB、bag、视觉和实机示例是后续操作方法，不表示本次已经运行并验证其效果。

更新：2026-11-24。旧底层驱动已清理；上层任务流程仍待 BR 适配，不能把手册中的任务开发示例理解为当前可执行比赛程序。

## 1. 当前可以做什么

| 能力 | 当前状态 | 你的下一步 |
| --- | --- | --- |
| 28 包编译、包/资源静态检查 | 已通过 | 用统一工具持续回归 |
| R2027 场地加载、布局测试 | 已通过无 GUI、无机器人检查 | 可先开发场地规则与静态模型 |
| 场地机器人描述/插件 | 构建与两种 Xacro 展开通过，机器人未运行 | 补齐依赖，隔离域中再验证运动学 |
| 主导航 | 源码可编译；没有 R2027 二维地图/定位闭环 | 先解决地图、TF、传感器输入，不直接打开自动任务 |
| 任务路径/动作 | 源码保留；旧路点/布局清空，mapper 分组关闭 | 用 R2027 坐标重新设计测试场景和规划输入 |
| 视觉 | 缺 PyTorch/Ultralytics/权重，GUI 缺 websockets | 选定模块后补齐依赖/模型并进行离线图像测试 |
| 真实底盘 | 驱动可编译，实机未验证 | 核对固件/协议与反馈；获得许可后分阶段试验 |
| 完整自动测试 | 仍有历史 lint 失败 | 记录原失败，保证改动不增加失败，再逐项修复 |

当前不是“运行一条 launch 就可以比赛”的完成品。先解决输入与接口，再调算法，最后集成控制。

## 2. 每天打开工程的步骤

```bash
cd ~/robocon_ws
source tools/env.bash
git status --short
./tools/robocon exec colcon list --base-paths src
```

`tools/env.bash` 设置当前终端的 ROS 环境、项目 install overlay、Livox SDK 库路径和 runtime 路径，不改全局设置。终端或编辑器若已经加载另一份 ROS/Pixi 工作区，请用新终端再加载本工程，避免继承错误的 Python/库路径。

使用 VS Code 可以在这个已加载环境的终端执行 `code .`。当前 C++/Python 补全设置不是全部包的精确配置；以真实构建结果为准。不要让编辑器选择输入旧项目的 Python 3.12/Pixi 环境，当前 ROS 扩展使用 `/usr/bin/python3` 的 Python 3.10。

检查当前命令来自哪里：

```bash
command -v python3
python3 --version
ros2 pkg prefix robot_navigation2
ros2 pkg prefix chassis_driver_BR
ros2 pkg prefix robocon_gazebo
printf '%s\n' "$ROS_DISTRO" "$ROBOCON_ROOT" "$ROS_LOG_DIR"
```

包前缀应指向当前 `install/<包>`。名字能找到不代表节点正在运行。

## 3. 先确定改哪里

| 你要改的功能 | 先检查参数 | 再改实现 | 主要编译包 |
| --- | --- | --- | --- |
| 区域路线搜索/策略 | wuer_config/config/mapper_vision.yaml、mapper_main.yaml；目前场地数据未配置 | vision/mapper_vision/src/mapper_area*.cpp、mapper_vision.cpp、mapper_main.cpp | mapper_vision |
| Nav2 到点纠偏、超时、动作衔接 | mapper_vision.yaml 的 correction 等 | vision/navigation_control/src/navigation_control.cpp | navigation_control |
| Nav2 规划/避障/速度 | robot_navigation2/config/nav2_params.yaml | 节点组合在 launch/navigation2.launch.py；新增自定义插件另建实际实现包 | robot_navigation2 |
| 视觉检测/伺服 | weapon_locater.yaml、visual_servo.yaml，权重与相机参数 | vision/weapon_locater/weapon_locater/weapon_servo_node.py | weapon_locater、wuer_config |
| 特征/PnP 目标定位 | kfs_locater.yaml | vision/kfs_locater/src/kfs_locater.cpp | kfs_locater、wuer_config |
| 点云裁剪 | cloud_crop_filter.yaml | cloud_crop_filter/cloud_crop_filter/node.py | cloud_crop_filter、wuer_config |
| 点云转扫描/栅格 | pointcloud_to_laserscan 的 launch；pcd2pgm/config/pcd.yaml | 对应包 src/*.cpp | pointcloud_to_laserscan / pcd2pgm |
| FAST-LIO 预处理/估计 | bringup/config/localization/mid360.yaml | vendor/fast_lio/src/preprocess.cpp、laserMapping.cpp、IMU_Processing.hpp | fast_lio、robocon_bringup |
| BR USB CDC 串口/应答 | chassis_driver_BR/config/chassis_driver.yaml | chassis_driver_BR/src/chassis_driver_node.cpp | chassis_driver_BR、robocon_bringup |
| 控制通道、停止、组合下行 | bridge 参数与 shared_constants.hpp | main/bridge/src/bridge.cpp | bridge |
| 比赛流程状态 | init_node.yaml 分组与实际状态要求 | main/main_node/src/main_node.cpp | main_node |
| 启停分组 | init_node.yaml | main/node_server/src/node_server.cpp | node_server、wuer_config |
| 新场地碰撞/出生位置 | simulation 的 world/SDF/Xacro/launch | tools/simulation 的编辑/生成工具；仿真插件 src | robocon_gazebo / r2027_robot_description |
| 消息/动作编号/接口 | interfaces_vis/msg、srv、shared_constants.hpp | 所有使用接口的生产者和消费者 | interfaces_vis 及全部下游 |

表中 wuer_config/vision/main 等省略前缀均位于 `src/wuer_rc`；bringup 指 `src/robocon_bringup`。

做一次改动时写清四件事：输入是什么、预期输出是什么、如何证明改进、失败时如何回到上一个**已提交**版本。例如“只优化 mapper_area2 搜索，不改变坐标单位和消息格式；用固定布局比较路径长度与计算耗时”。不要同时改路线、TF、速度上限、串口字段，再靠整机是否移动判断哪处正确。

## 4. 编译工具与命令

### 4.1 完整构建

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build
source tools/env.bash
./tools/robocon prepare-wuer
./tools/robocon check
```

`build` 实际执行：在子进程清除旧 overlay 变量 → 加载系统 Humble → CMake 构建并安装 Livox SDK 到 deps/livox_sdk2 → `colcon build --base-paths src --symlink-install --executor sequential`。默认 CMake 类型为 Release。小内存虚拟机使用一个编译任务。

prepare-wuer 只在首次初始化或新增模板文件时需要；它不覆盖已有运行参数。构建成功后启动新进程；已运行节点不会因为编译完成自动替换内存中的代码。

### 4.2 局部构建

完整构建至少成功一次后，修改单一实现且依赖已经安装，可以：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-select mapper_vision
source tools/env.bash
```

包从未构建、依赖也需要一起构建时：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-up-to navigation_control
```

`--packages-select` 只选列出的包；`--packages-up-to` 包含其递归依赖。两种命令经过 colcon 参数接口检查；具体修改后的算法仍需测试。统一脚本即使局部构建也会先增量检查 SDK，这是正常行为。

修改公共消息、头文件、导出 API 时不要只构建接口包：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build \
  --packages-above-and-dependencies interfaces_vis
```

该选择包含接口包、下游使用者及所需依赖；最稳妥的提交前回归仍是完整 build。接口发生不兼容变化后，要重启全部使用者，避免运行进程和新消息类型混用。

### 4.3 Python、YAML、launch 是否需要编译

| 修改 | 操作 |
| --- | --- |
| C++ 实现/头文件 | 必须重新构建对应目标，公共接口改变时重建下游 |
| Python 实现 | symlink-install 通常能直接反映源码变化；仍建议 build/check，并重启进程 |
| setup.py 的入口、安装文件列表、package.xml | 必须重新构建，检查 ros2 pkg executables |
| 已有 launch/YAML | 可能是链接，不能依赖猜测；构建拥有包，check 确认安装资源一致 |
| 新增源码文件、配置、消息 | 更新 CMake/setup 安装或生成声明再构建 |
| runtime/wuer/config 参数 | 不靠编译生效；需要节点重新读取或重启，部分参数有动态回调，逐项核实 |

### 4.4 调试构建与代码补全

下面以 pcd2pgm 为例生成含调试信息的 C++ 程序；它在显式离线输入下不访问硬件：

```bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-select pcd2pgm \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

编译数据库在 `build/pcd2pgm/compile_commands.json`。VS Code C/C++ 扩展的 `compileCommands` 指向该文件，可按真实 include/宏定义分析当前包。换包时换成对应文件，不要为了消除红线随意修改算法 include。

普通 build 默认传入 Release；下次普通构建可能恢复 Release。多包调试要显式指定所需包和调试类型。调试构建流程是建议用法，本次没有为文档改动重编译所有包为 Debug。

## 5. 参数怎样真正生效

### 5.1 普通 ROS 参数与项目配置不是同一种格式

Nav2、chassis 等文件是节点名/ros__parameters 结构；可以作为 Node parameters 或 `--params-file`。Wuer 的 mapper_vision.yaml、init_node.yaml 是代码使用 YAML 库自行读取的结构；kfs_locater.yaml 是 OpenCV FileStorage。**不能把所有 YAML 都直接传给 `--params-file`**。

先从 launch 的 `parameters=`、代码的 `declare_parameter/get_parameter` 或 `YAML::LoadFile` 找实际读取点：

```bash
rg -n 'parameters=|params_file|yaml_config_path|config_path|YAML::LoadFile' \
  src/wuer_rc/vision/mapper_vision src/wuer_rc/wuer_config
```

### 5.2 模板与现场副本

```bash
diff -u src/wuer_rc/wuer_config/config/mapper_vision.yaml \
  runtime/wuer/config/mapper_vision.yaml
```

选定改动应保留在源码模板，还是只做本次运行实验。将需要的字段逐项同步到运行副本；没有差异时 diff 返回 0，有差异返回 1 是正常行为。不要通过删除 runtime 配置强迫初始化脚本覆盖未保存的标定。

推荐流程：修改源码模板 → 构建 wuer_config → 比较运行副本并人工合并指定字段 → 重启对应节点 → 用节点日志/ROS 参数或配置加载日志确认实际读到的值。GUI 对布局的编辑只在运行副本，不会自动形成版本提交。

ROS 动态参数示例（节点已在获准的测试环境运行时）：

```bash
ros2 param list /cloud_crop_filter
ros2 param describe /cloud_crop_filter box_half_xy
ros2 param get /cloud_crop_filter box_half_xy
```

参数 `set` 会改变行为；只有确认节点实现了对应更新逻辑、且处于允许的测试环境才使用。服务返回成功并不保证所有算法内部缓存即时更新；重新读取参数并验证输出。

## 6. 运行：按功能逐层启用

### 6.1 最低风险检查

```bash
./tools/robocon check
ros2 launch robocon_bringup navigation.launch.py --show-args
ros2 launch robocon_bringup mapping.launch.py --show-args
ros2 pkg executables mapper_vision
ros2 pkg executables weapon_locater
```

show-args 只检查启动描述/参数可生成，不证明 TF、硬件、依赖全部可用。pkg executables 输出 ROS **可执行名**，与源码文件名、节点运行名可能不同。

### 6.2 R2027 场地

已验证的自动检查：

```bash
./tools/robocon exec python3 -B tools/offline_sim_smoke.py
cat runtime/validation_r2027/result.json
```

手工无界面查看，选择与实机不同的域和 Gazebo 端口（不要同时运行自动检查占用同一端口）：

```bash
export ROS_DOMAIN_ID=163
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11347
ros2 launch robocon_gazebo robocon_gazebo.launch.py gui:=false paused:=true
```

第二终端加载相同环境/域后才能看到该场地。Ctrl+C 让对应 launch 收尾，不用 `pkill -f ros` 杀掉不相关进程。GUI、机器人运动和任务控制是下一阶段验证，不能把“场地加载成功”解释成“机器人自主导航成功”。

### 6.3 主导航：必须先有新地图和定位

以下是满足前置条件后的用法，本次不运行；占位路径必须替换为真实文件：

```bash
ros2 launch robocon_bringup navigation.launch.py \
  map:="$ROBOCON_ROOT/runtime/maps/r2027_map.yaml" autostart:=false
```

需要的输入：有效新二维地图、`map -> odom -> base_link`、`/Odometry`、`/scan`，以及正确的传感器外参与时间源。`autostart=false` 下等待配置是预期状态；不要为了“让车动”直接打开全部生命周期或连接尚未验收的 BR cmd_vel。

具备新地图后的离线服务检查：

```bash
./tools/robocon exec python3 -B tools/offline_smoke.py \
  --profile wuer --map "$ROBOCON_ROOT/runtime/maps/r2027_map.yaml"
```

它只配置控制相关生命周期，激活地图服务，不发目标。该脚本以前用已删除地图通过过检查；新 R2027 地图尚未提供，不能沿用以前结论。

### 6.4 MID360 / FAST-LIO / 真实底盘

下面命令会访问硬件，只在当次现场获准、确认急停和设备状态后执行：

```bash
ros2 launch robocon_bringup lidar.launch.py
# 或整条雷达建图链，避免与上一条重复启动驱动
ros2 launch robocon_bringup mapping.launch.py lidar_format:=custom
ros2 launch robocon_bringup chassis.launch.py
```

FAST-LIO 的 custom/pointcloud2 要通过同一 lidar_format 参数配对，不要只改一个节点的消息类型。真实底盘 `/cmd_vel` 不是标准偏航速度约定；本手册不提供把 Nav2 直接接底盘的命令。

### 6.5 Wuer 任务后端

```bash
# 仅查看，不启动任何节点
ros2 launch robocon_bringup wuer_backend.launch.py --show-args
```

实际运行后端会提供能启动硬件/控制节点的组服务。本次未执行。`init_groups=[]`、`mapper=[]` 是当前明确边界。不能在没有新任务坐标和协议核实的情况下恢复旧分组。

`core/state/external/mapper` 已清空，旧状态机缺少 BR 反馈接口，不能直接恢复；`vision` 仍会访问相机并包含控制输出。GUI 并非只读监视窗口。确认每个组会启动哪些节点后才启用。

## 7. 自动检查与测试结果怎么看

```bash
./tools/robocon check
./tools/robocon test
```

check 不启动节点，检查包/配置/安装资源；test 使用隔离域运行 colcon 已注册测试。**不等于遍历执行所有叫 test 的脚本**。相机、目标发送、test_bridge、手工端到端程序需要单独授权/条件。

仅回归当前资源契约和场地布局：

```bash
./tools/robocon test --packages-select robocon_bringup robocon_gazebo
./tools/robocon exec colcon test-result \
  --test-result-base build/robocon_bringup --verbose
./tools/robocon exec colcon test-result \
  --test-result-base build/robocon_gazebo --verbose
```

注意：tools/robocon test 最后会汇总整个 build 的历史测试结果。即使这次选中的两个包通过，末尾仍可能出现其他包之前的 lint 失败。不要删结果文件制造全绿，应检查具体包结果和测试时间。

当前基线有格式/版权检查、远程 XML schema 获取等失败。出现新失败时先比对 baseline，区分本次功能回归、已有风格问题与环境缺项。对算法改动应增加有实际意义的测试，例如固定场地输入、不可达路径、空点云、错误坐标单位或超时处理；不要只测试代码“能导入”。

## 8. 编译报错定位

保存一次构建的完整日志并保留真实退出状态：

```bash
mkdir -p runtime/dev
set -o pipefail
ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-select mapper_vision \
  2>&1 | tee runtime/dev/build_mapper_vision.log
```

日志目录仅在你需要记录时创建。`pipefail` 防止 tee 成功掩盖编译失败。先处理第一条真正的 error，后面“not processed/aborted”经常只是依赖连锁结果。

```bash
rg -n 'error:|fatal error:|CMake Error|undefined reference|Failed' \
  runtime/dev/build_mapper_vision.log
tail -n 80 log/latest_build/mapper_vision/stderr.log
```

| 报错类型 | 排查顺序 |
| --- | --- |
| `fatal error: xxx.hpp: No such file` | 文件是否存在 → include 路径 → package.xml/CMake 直接依赖 → 依赖包是否构建安装 |
| `Could not find ...Config.cmake` | 系统依赖是否存在 → 拼写/rosdep 键 → 项目 overlay → 是否依赖未构建 |
| `undefined reference` | 头文件不等于已链接；查 target_link_libraries/ament_target_dependencies、库导出和 ABI |
| `Package ... not found` | 新终端 source → ros2 pkg prefix → manifest/build_type/ament 索引安装 |
| Python `ModuleNotFoundError` | 确认解释器、模块安装和入口；编译 Python 包成功不证明第三方库存在 |
| `Killed` / 内存不足 | 先设 ROBOCON_BUILD_JOBS=1，查 free -h；不要先删源码 |
| CMake 缓存指向旧路径 | 确认工作区迁移；针对受影响包用 --cmake-clean-cache 重配，避免无分析地整目录清理 |
| Installed resource missing/stale | 修改的是哪个包 → 资源是否安装 → 重建拥有包 → 再 check；不要手补 install |

依赖检查只读：`rosdep check --from-paths src --ignore-src --rosdistro humble`。不要因报缺项就自动安装另一套 ROS 或修改全局 Python。

## 9. 运行报错定位

### 9.1 第一层：节点和话题是否存在

在已获准的运行环境中：

```bash
ros2 node list
ros2 node info /cloud_crop_filter
ros2 topic list -t
ros2 topic info /cloud_registered_body --verbose
ros2 topic info /nav_cmd_vel --verbose
ros2 topic info /cmd_vel --verbose
```

没有节点先查 launch 日志和进程退出码；有节点没输入查发布者、名字/namespace、域号、QoS；输入有但输出空，再查过滤参数和算法逻辑。

### 9.2 第二层：数据、时间与 TF

```bash
ros2 topic hz /livox/imu
ros2 topic echo /Odometry --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
ros2 lifecycle get /controller_server
ros2 param get /controller_server use_sim_time
```

三算法统一入口使用 odom/base_link；安装标定默认未启用时仅有 /lio/raw 的 IMU 原点估计，不应期待底盘 TF。仿真/回放要统一 use_sim_time 并有 `/clock`；等待 TF 不应通过乱补静态变换解决。

话题 echo/hz 是只读订阅，但高频大点云输出会占用资源；先看 info，再限制观察时间，避免在赛前把终端灌满。

### 9.3 第三层：日志和退出原因

```bash
ls -lt runtime/ros/log
rg -n 'ERROR|FATAL|Traceback|exception|process has died' runtime/ros/log
```

若日志很多，改成具体最新目录。`ROS_LOG_DIR` 和 launch 输出决定实际日志位置；不要只盯着 `log/latest_build`，那是构建日志。

提高某个节点日志级别的通用形式是 `ros2 run <包> <可执行名> --ros-args --log-level debug`，但这会启动节点；要先确认不是驱动或运动控制节点。launch 里可给单个 Node 设置 ROS arguments，避免全系统 debug 影响频率。

错误退出时记录：完整启动命令、参数文件、软件版本、输入数据、首次错误、退出码。只截最后一行 `process has died` 通常不足以定位问题。

## 10. 调试 C++

优先采用“离线输入 + 单节点 + 调试构建”。GDB 会暂停线程；真实底盘/桥接程序断点可能触发超时或阻塞反馈，因此本次不对实机进程做断点调试。

示例：先取得一个来自 R2027 的有效 PCD，再调试 pcd2pgm（当前没有该文件）：

```bash
source tools/env.bash
export ROS_DOMAIN_ID=163 ROS_LOCALHOST_ONLY=1
ros2 run --prefix 'gdb --args' pcd2pgm pcd2pgm_node --ros-args \
  -p file_directory:="$ROBOCON_ROOT/runtime/maps/" -p file_name:=r2027_cloud
```

GDB 常用操作：

```text
break pcd2pgm::PCLFiltersNode::getParameters
run
bt
info locals
print file_directory_
next
step
continue
thread apply all bt
quit
```

断点找不到：确认带符号构建、源码与二进制匹配、C++ 名字/重载正确；优化可能使变量不可见。崩溃先 `bt` 找项目栈帧，不要只看到 libc 就判断“系统坏了”。程序卡住时检查各线程栈、互斥锁和 executor：navigation_control 使用多线程 executor，阻塞服务回调与 action 回调的关系必须保留。

组件运行在容器中时，调试的是容器进程，单独执行同一个组件可能改变 executor 和线程行为。先用单节点定位纯算法，再回到实际组合验证；不得随意改 executor 来让调试现象消失。

## 11. 调试 Python

先做不执行节点的语法检查：`./tools/robocon check`。再用可控离线数据测试纯函数。检查模块是否存在可用：

```bash
python3 - <<'PY'
import importlib.util
for name in ('rclpy', 'numpy', 'cv2', 'websockets', 'torch', 'ultralytics'):
    print(name, bool(importlib.util.find_spec(name)))
PY
```

本命令只查询模块，不加载模型或摄像头。

`pdb` 可用于只处理文件/数组的工具。例如调试离线点云测试前，先阅读其代码确认没有硬件访问，然后：

```bash
python3 -m pdb src/wuer_rc/test/test_py/test_py/test_cloud_crop_filter.py
```

常用命令：`b 行号`、`n`、`s`、`p 变量`、`where`、`c`、`q`。这是手工调试示例，不作为本次新增的测试结果。该脚本检查的是合成点云逻辑，不能替代真实 crop 节点的 TF/消息回归。

视觉调试顺序：固定输入图像/视频 → 单帧检测质量 → 重复帧稳定性/耗时 → TF/相机标定 → 伺服控制。先不要把 detector 和运动输出一起运行。YOLO 的 model_path 必须指向已验证本地文件，不能在缺权重时自动下载任意模型。

## 12. 数据录制、回放和性能比较

下列方法仅在已有合适输入、并获准的环境中使用；当前未执行录包/回放。

```bash
mkdir -p runtime/bags
ros2 bag record -o runtime/bags/mid360_trial_001 /livox/lidar /livox/imu /tf /tf_static
ros2 bag info runtime/bags/mid360_trial_001
```

输出目录使用新编号，不覆盖已有试验。录制前检查磁盘空间和消息类型。先录必要测量，避免 `-a` 无意录入控制话题。

离线回放放在隔离域，停止真实驱动及底盘；回放可能重放运动话题，因此只选测量：

```bash
export ROS_DOMAIN_ID=163 ROS_LOCALHOST_ONLY=1
ros2 bag play runtime/bags/mid360_trial_001 --clock --topics /livox/lidar /livox/imu
```

另一个同域终端启动 `mapping.launch.py start_lidar:=false use_sim_time:=true`，并按 bag 实际类型选择 lidar_format。外参/静态 TF 需要明确所有者，不能把旧记录的全局 TF 不加分析地搬到新场地。

比较算法要固定：输入数据、参数、地图、随机种子、构建类型、CPU 条件。记录精度、路径长度、规划耗时、内存、失败率，而不是只比较“终端感觉更流畅”。不要用本机 `time` 的单次结果替代统计。

## 13. 一次完整改进示例：修改区域规划

1. 阅读 mapper_vision 的 logics.md、区域实现及消息，确定单位和坐标。R2027 任务输入尚未建立，先写明确的合成布局/几何测试。
2. 改 `src/wuer_rc/vision/mapper_vision/src/mapper_area2.cpp`；需要类字段时改相应 include。不要改 install 中的同名文件。
3. 把搜索策略提取成可在无 ROS/硬件条件调用的纯逻辑（如果当前代码难以测试），测试边界包括无可行路径、重复点、满载/空场、动作顺序。
4. `ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-select mapper_vision`；处理第一处编译错误。
5. `./tools/robocon check` 和实际注册的算法测试。没有新增测试前，colcon 的 lint 成功不能证明路径算法正确。
6. 在隔离测试环境用固定输入比较旧/新结果；本机当前没有完整任务 mock 入口，不直接运行现有会发导航目标的手工脚本作为替代。
7. 接入真实 R2027 地图/场地坐标、标定及协议之后，才恢复 mapper 分组；明确每个动作的触发/完成/超时。
8. 记录结果并提交代码、配置和测试；未验证内容继续标注，不把猜测写成已验证流程。

## 14. 新功能怎么加入

- 现有职责内的小功能，修改所属包；新传感器/新定位器/新任务执行器有独立实现时才建包。
- 驱动只负责设备、测量和诊断；任务模块通过消息/服务/action 使用下层能力，不直接打开串口。
- package.xml 声明直接依赖；CMake/setup 声明实际目标、入口和资源安装；资源用 ament 路径。
- 先有可独立验证的入口，再接入 bringup 或 Wuer 分组；默认不启动未验证硬件。
- BR Twist 保持角速度语义，仍须确认通道交换/取反与车体坐标。新增适配器需要实测运动学和固件约定，不能只换话题名。
- 新地图存储及 metadata 在资源实际产生时建立，不提前创建空地图包。至少记录场景来源哈希、坐标、分辨率、生成方法及定位约定。
- 新增测试要能区分算法缺陷和环境失败；自动 CI 不应调用硬件、摄像头或目标发布脚本。

## 15. Git、变更回退与赛前操作

此前备份已按要求删除。当前 `.git` 尚无首个提交，且有已暂存和未暂存内容；**没有提交的改动无法用 git log/checkout 当作稳定基线恢复**。本次没有替你设置身份、提交或推送。

先审查工作目录与暂存区：

```bash
git status --short
git diff
git diff --cached
```

完成审查、配置自己的仓库本地身份后，由你创建首个基线提交：

```bash
# 仅在确认文件范围后操作；不要照抄示例身份
git config --local user.name '你的名字'
git config --local user.email '你的邮箱'
git add README.md ARCHITECTURE.md AGENTS.md .gitignore .vscode src tools third_party docs
git add -u
git diff --cached --stat
git commit -m 'Establish R2027 development baseline'
```

`git add -u` 会更新已有跟踪文件的修改/删除，执行前核对 status；它不自动加入所有未跟踪产物。提交后再按 `feature/功能名`、`fix/问题名` 开分支。没有设置远端时提交仍只保存在本机；外部同步由你确定。

回退优先用明确提交的 revert 或针对性还原；不要在有未保存参数/代码时运行 `git reset --hard` 或 `git clean -fdx`。runtime 不进 Git，确认有价值的标定/场景参数后，应人工整理进源码模板再提交。

赛前固定操作流：

1. 选定代码提交与比赛场地配置，确认没有现场未记录改动。
2. 完整 build/check/test，逐项解释剩余失败；不能沿用“以前编译过”。
3. 新地图/坐标/外参/模型权重与这次比赛环境一致，文件和哈希可追踪。
4. 先无机器人场地/离线输入，再获准进行传感器与静止反馈，随后才做受控运动和任务。
5. 按实际话题检查 command owner、TF owner、反馈新鲜度和生命周期；控制协议不匹配时不进入运动试验。
6. 固定启动命令、配置、急停/停机顺序和操作者分工；只启动选定的一套定位与导航。
7. 保存当前测试结果，记录失败重现步骤。比赛现场避免临时升级系统依赖、同时修改多个算法模块。

## 16. 下阶段建议优先级

规则、MID360 迁移与 Point-LIO/Super-LIO 路线详见 [br_transition.md](br_transition.md)。定点导航暂缓。

1. 创建可追踪的 Git 基线，明确当前剩余测试失败清单。
2. 底盘已确定为 chassis_driver_BR；先验证协议、轴映射及暂停/恢复，再做控制适配。
3. R2027 场景中的传感器/定位链、二维地图和 TF/坐标验证。
4. 基于新场地的任务几何与单元测试，再恢复 mapper 分组。
5. 补齐选用的视觉依赖和权重，先离线评估，再接入任务。
6. 分阶段完成硬件/仿真控制回归和整机验收；不要把当前可编译源码称为已完成比赛系统。


## 17. BR 驱动日常修改流程

1. 设备/方向/超时调参改 `src/chassis_driver_BR/config/chassis_driver.yaml`；协议改 `src/chassis_driver_BR/src/chassis_driver_node.cpp`，帧尾检查在 reply_protocol.hpp。不要修改旧路径或 install。
2. `ROBOCON_BUILD_JOBS=1 ./tools/robocon build --packages-select chassis_driver_BR robocon_bringup`，然后 `source tools/env.bash`。新增消息接口时先按依赖顺序完整构建。
3. `./tools/robocon check`；`./tools/robocon test --packages-select chassis_driver_BR robocon_bringup`。test 最后会汇总全工作区历史结果，退出非零时先看具体失败包。协议测试与 15 项入口测试不启动硬件。
4. 仅查看入口参数：`ros2 launch robocon_bringup chassis.launch.py --show-args`。YAML 修改重建后生效，device/dry_run/swap_xy/invert_x/y/z 非空 launch 参数优先于 YAML。
5. 后续无串口调试可用 `ros2 launch robocon_bringup chassis.launch.py dry_run:=true`；这只是可用方式，本轮未执行节点、未发布命令。帧字节测试优先用纯 C++ 用例；frame_probe.py 默认会打开设备，不能自动执行。
6. 实机运行须另外获准。检查 diagnostics 的 serial_open、tx_frames、rx_frames、reply_age_ms；/chassis_tx_frame 只是组帧结果，回包不是运动或里程计证明。调试器流程沿用本手册 GDB 章节，但调试真实 driver 仍会打开串口。
7. 记录固件版本、配置、轴向与限速验收。不要靠更改帧格式修复机械方向，不把 /nav_cmd_vel 或 /navigation/cmd_vel 直接重映射到底盘。
