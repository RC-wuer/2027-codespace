# R2027 场地与地图基线

唯一当前场地来源为用户补充的 r2027_gazebo_model_copy。两个原生包迁移到 src/simulation，tool 迁移到 tools/simulation。原输入包含未提交修改，均作为最新内容接收；未按 Git HEAD 回退。原生网格、碰撞、机器人和模型名称保留。

## 可复现操作

```bash
source tools/env.bash
ROBOCON_BUILD_JOBS=1 ./tools/robocon build
./tools/robocon check
./tools/robocon exec python3 -B tools/offline_sim_smoke.py
```

已验证：暂停、无 GUI、无机器人时加载完整 robocon_ground_full；只读取 GetEntityState，确认没有 r2027_robot；/cmd_vel 发布者为 0；正常退出。域为 163，Gazebo master 端口为 11347，结果在 runtime/validation_r2027/。

场地日常入口（已验证无界面场地，GUI 未实测）：

```bash
ros2 launch robocon_gazebo robocon_gazebo.launch.py gui:=false paused:=true
# 或包装脚本
./tools/simulation/scripts/run_gazebo.sh --headless paused:=true
```

场地 launch 的默认 gui=true 会打开天空块/地基块窗口；需要桌面会话。模型只从当前包安装位置解析，不搜索已删除的旧用户场景库，也不修改代理。

仿真机器人入口：`ros2 launch r2027_robot_description robocon_robot.launch.py`。仅完成 launch 参数检查、planar/physics 两种 Xacro 展开和插件构建；没有启动机器人或发布速度。模型是麦克纳姆底盘，不是实机四舵轮等价模型。`physics` 需要 topic_tools 等缺失依赖；任何仿真控制须与实机 ROS 域隔离。

## 地图边界

此次输入是 Gazebo 世界与模型，不含 Nav2 地图 YAML/PGM、PCD 或 Odin 重定位 BIN。旧地图和历史静态变换已删除。导航传入空 map 会报错，不能退回旧资源。

后续应从该场地获取传感器数据并建图，或实现有明确高度/可通行性规则的几何栅格化，再验证坐标、分辨率及定位。当前不凭地面视觉截图或默认零变换伪造导航图。原机器人也未提供已验证的雷达/定位链，因此不宣称仿真自主导航完成。

R2027 输入内部自带原始薄片模型和 MuJoCo 示例，作为这份新输入的母版/独立示例保留；默认入口只使用完整碰撞场地，不提供旧工作区场景回退。MuJoCo 未构建或运行，依赖仅建议放 deps/mujoco_venv。

## 工具维护

- `tools/simulation/scripts/run_field_editor.sh`：本地编辑器；未启动。模型路径已修正到 src/simulation，备份目录为 runtime/simulation/sdf_backup；应用后通过 tools/robocon 构建。
- `gen_full_collision.py`、`strip_fixed_tower_tops.py`、`set_face_colors.py`：路径已随迁移修正。本次没有运行生成器，保留用户补充的网格与碰撞内容。
- 两个场地布局自检纳入 robocon_gazebo 的 CTest；不访问 Gazebo、不生成实体。
- 原文档留在 docs/upstream/r2027_gazebo.md 供来源追溯，其中旧工作区路径/代理操作以当前手册为准。

## 删除与来源证据

原 R2027 接入前备份曾通过 tar --compare，原 SHA256 为 b76a62ac7c707f68686244cd0f6744f3ae4b3d956957d2fc90400b4532b65915。**该备份现已按用户要求删除，不能恢复旧输入 Git 历史或旧地图。** 当前使用的场地源码与模型仍保留。

1739 个旧资源文件的删除哈希记录于 r2027_map_reset.json；旧安装地图链接也已移除，构建规则不再安装旧目录。当前源码/数据/运行区域没有旧 PGM/PCD/XCF。后续备份和归档删除记录见 development_cleanup.json。

mapper_vision.yaml 中保存的旧方块布局、target_offset，以及 mapper_main.yaml 中保存的旧任务路点已清空；保留必要的配置结构和非地图控制参数。mapper 分组默认关闭。源模板与运行副本已同步，原值的历史哈希见 r2027_map_reset.json 的 reset_configurations，原文件不再保存在本地备份中。
