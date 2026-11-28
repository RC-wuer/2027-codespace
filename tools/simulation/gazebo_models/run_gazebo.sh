#!/usr/bin/env bash
# ROBOCON 场地 GazeBo 一键启动脚本
# 用法: ./run_gazebo.sh          启动带界面的 Gazebo
#       ./run_gazebo.sh --headless  只起 gzserver (无界面, 用于 ros/仿真服务)
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ROS 2 Humble 环境: 为 gazebo_ros 插件 (spawn_entity/delete_entity 服务) 提供运行时
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    echo "[INFO] 已加载 ROS 2 Humble 环境"
fi

# 模型路径: 优先用本仓库内的 robocon_ground, 不需要复制到 ~/.gazebo/models
export GAZEBO_MODEL_PATH="${SCRIPT_DIR}${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"

# 强制 gztransport 走本机回环: 避免多播到不可达网卡导致的
# "Exception sending a multicast message: Network is unreachable" 刷屏
export GAZEBO_IP=127.0.0.1

WORLD="${SCRIPT_DIR}/robocon_track.world"

# ROS 桥接插件: 让 spawn_red_blocks.py 等 ROS 工具可以动态生成/删除模型
ROS_PLUGINS=(-s libgazebo_ros_init.so -s libgazebo_ros_factory.so)

if [ ! -f "$WORLD" ]; then
    echo "[错误] 找不到 world 文件: $WORLD"
    exit 1
fi
if [ ! -d "${SCRIPT_DIR}/robocon_ground" ]; then
    echo "[错误] 找不到模型目录: ${SCRIPT_DIR}/robocon_ground"
    exit 1
fi

# 检查 Gazebo 是否安装
if ! command -v gazebo &>/dev/null && ! command -v gzserver &>/dev/null; then
    echo "[错误] 未检测到 Gazebo, 安装方法 (Classic):"
    echo "    sudo apt install gazebo libgazebo-dev"
    echo "  或按官方教程: http://gazebosim.org/tutorials?cat=install"
    exit 1
fi

echo "[INFO] world:  $WORLD"
echo "[INFO] 模型路径: \$GAZEBO_MODEL_PATH = $GAZEBO_MODEL_PATH"

if [ "$1" = "--headless" ]; then
    echo "[INFO] 无界面模式启动 gzserver ..."
    exec gzserver --verbose "${ROS_PLUGINS[@]}" "$WORLD"
else
    echo "[INFO] 启动 Gazebo ..."
    exec gazebo --verbose "${ROS_PLUGINS[@]}" "$WORLD"
fi
