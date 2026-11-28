# 工具链与环境依赖

主机验证基线：Ubuntu 22.04、ROS 2 Humble、Python 3.10、CMake 3.22.1、GNU C++ 11、PCL 1.12.1、Eigen 3.4.0、APR 1.7.0。
本机 Nav2 bringup 为 1.1.20，RViz 为 11.2.29；以实际安装包为准。

## 职责

| 工具 | 用途 |
| --- | --- |
| Git | 自研与 vendored 源码的统一版本历史 |
| SHA256 / tar | 文件校验与用户明确安排的备份操作；当前无历史 tar 恢复点 |
| rosdep | 检查/解析 package.xml 的系统依赖 |
| CMake + colcon/ament | 本地 SDK 与五个 ROS 包构建 |
| pytest + colcon test | 资源、消息类型配对、输出隔离契约 |
| ROS 2 CLI / TF / lifecycle | 已运行模块的状态排查 |
| RViz | 地图/点云可视化，图形界面与硬件链尚待现场验证 |

目前不需要 Docker、Git LFS、DVC、额外工作区管理器或空 CI 框架。两份参考 PCD 共约 22 MB，先直接版本化并注明来源；数据明显增长时再制定外部数据仓库策略。

## 新机器

由操作者安装 Ubuntu 22.04、ROS 2 Humble 及开发工具。至少需要 build-essential、cmake、python3-colcon-common-extensions、python3-rosdep、python3-pytest、python3-yaml、libpcl-dev、libeigen3-dev、libapr1-dev、ros-humble-nav2-bringup、ros-humble-rviz2、ros-humble-pcl-ros、ros-humble-pcl-conversions、ros-humble-ament-cmake-pytest。

在 rosdep 已初始化且索引可用的机器上：

```bash
rosdep check --from-paths src --ignore-src --rosdistro humble
# 只有操作者决定安装系统依赖时再执行：
# rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

上述安装命令未在本次重构执行。依赖检查使用本机已有 rosdep 索引，未修改系统环境、代理或 apt 配置。

`tools/robocon build` 编译仓库内 SDK 到 `deps/livox_sdk2`，随后设置构建前缀并编译 ROS 包。不依赖旧 `/usr/local` SDK，但也不删除或改写该系统安装。运行环境将本地 SDK 库加入当前 shell 的 LD_LIBRARY_PATH。

精简后的源码快照无需 git submodule update；原子模块 ikd-Tree 的源码已经纳入统一根仓库，其原始版本在 third_party 文档记录。运行产物完全排除于 Git。

## 当前增量（2026-11-23）

当前源码包含 28 个 ROS 包，直接声明见 packages.md。系统 Humble / Python 3.10 是唯一 ROS 构建环境；原 Wuer Pixi 锁使用 Python 3.12，历史归档已删除，未启用。

28 包实际构建通过，不代表所有可选入口运行依赖已具备。最新 rosdep check 缺项：

| 缺项 | 影响 |
| --- | --- |
| python3-websockets | Wuer GUI 后端不可运行；gui 默认 false |
| ros-humble-topic-tools | 仿真 physics 模式的话题转接 |
| ros-humble-tf-transformations | 新仿真/控制工具的可选运行依赖 |
| ros-humble-ament-cmake-clang-format | 导入 PCD 包的格式检查依赖 |
| torch、ultralytics（Python 模块） | YOLO 视觉运行；编译 Python 包不会检验它们 |
| 经验证的 YOLO .pt / R2027 二维地图 | 未随输入提供，不下载替代品 |

本次未修改系统、未运行 apt/pip 安装。需要这些能力时，先决定启用模块，再补齐对应依赖并单独验证。若为 Python 扩展建立环境，应放项目 deps，保持 Python 3.10 并能使用系统 Humble 扩展；不要混入 Pixi 的 ROS/Python 3.12。当前未创建或验证这样的环境。

Gazebo Classic 11、gazebo_ros/gazebo_dev 在本机可用，场地无机器人验证通过。MuJoCo 与 ONNXRuntime 未安装或运行；是独立可选示例，不阻塞 ROS 构建。
