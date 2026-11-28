> 历史记录（2026-11-23），不作为当前启动指南。2026-11-24 已删除 pc_chassis_driver、Odin、stm32，停用旧控制分组；当前事实见 [br_transition.md](br_transition.md)。

# Wuer 与底盘输入整合

日期：2026-11-23。基线来自用户提供的 pc_chassis_driver、wuer_rc_source_20261013，后续地图要求由 R2027 仿真输入覆盖。

## 决策与迁移

| 原内容 | 当前位置/处理 |
| --- | --- |
| 根目录 pc_chassis_driver | src/pc_chassis_driver；C++/CMake/package.xml 与旧版完全一致。保留适配当前路径及 TF 实际语义的本地 README |
| Wuer src/main、src/vision、接口/工具/测试 | src/wuer_rc 下保持原生包名与原组织 |
| Wuer odin_ros_driver | src/vendor/odin_ros_driver，附带 amd/arm SDK 静态库 |
| Wuer param | wuer_config/config 模板；运行副本在 runtime/wuer/config |
| Wuer map.pgm/map.yaml、XCF、临时点位记录 | 根据后续用户要求删除；其历史备份也已明确要求删除 |
| Wuer 原根目录脚本、Pixi、README/CLAUDE、归档和编辑器上下文 | 曾移至历史归档；本次已删除，当前用统一开发手册 |
| Python 包的重复 CMakeLists | 已删除；以 manifest 声明的 ament_python 为准 |
| 旧 main_start_launch | 已删除；当前用 robocon_bringup/wuer_backend.launch.py |

源码和构建中的主要修复：补齐 Python ament 索引及清单安装；修正不存在的 Map 消息引用；配置加载移除原用户名路径；GUI 可变配置写 runtime；禁用 GUI 调用历史 start/clean 广泛杀进程脚本；任务 /map 改为 /task/field_map；Nav2 controller/behavior→smoother→/nav_cmd_vel 路由完整；地图工具要求显式 PCD；Odin 设备输出和控制文件移到 runtime/odin。

新输入的实际算法参数优先。旧 robocon_nav 仅用于不同 TF/硬件假设的 FAST-LIO 方案；统一 navigation.launch.py 已切换到新增 robot_navigation2。R2027 更新后，两套方案均无默认地图，无历史静态对齐。

## 启动和配置

```bash
./tools/robocon build
./tools/robocon prepare-wuer
./tools/robocon check
source tools/env.bash
ros2 launch robocon_bringup wuer_backend.launch.py --show-args
```

上述静态流程已验证。实际启动 wuer_backend 会提供可启动硬件的组管理服务，本次没有运行。默认 init_groups=[]，GUI 关闭；需要 websockets 才能打开 GUI。原图形客户端未随此次输入提供，不承诺完整 GUI 可用。

外部分组保留 Odin/点云处理入口；导航与 PCD 不再自动随外部分组启动，因为旧地图已经删除。必须选定新二维地图，并验证定位链后单独启动导航。保存的旧任务路点、布局和 target_offset 已清空，mapper 分组现在为空；算法中的几何假设和视觉标定还须与 R2027 核对，不能直接执行任务。

修改模板后 rebuild，人工比较 runtime/wuer/config。prepare-wuer 只创建缺失项，避免覆盖现场参数。GUI 原 Start/Clean 脚本按钮返回明确错误；使用 launch 终端管理进程，节点仍可通过分组服务管理。

## 控制边界和未完成事项

- Wuer bridge/stm32 与 pc_chassis_driver 是不同固件协议；保留两者源码不代表协议互通。
- Wuer Nav2 假设全向速度；四舵轮固件目前使用舵角。没有运动学转换器。
- Odin 源码可编译，USB、标定、重定位和设备控制未验证。默认 mode=2，但重定位地图为空，必须补齐当前场地数据。原驱动仍包含异常路径的 pkill 行为，实机验证前须审查进程退出范围。
- YOLO 模型不会自动下载；model_path/ROBOCON_WEAPON_MODEL 必须指向用户提供、验证过的本地权重，当前未提供。
- 新 PCD 工具只发布栅格消息；高度切片/滤波参数仍需针对 R2027 场景验证。
- 手工 test_py、test_bridge、摄像头测试脚本可能发服务、目标或访问设备，未执行。自动测试不会调用其 main。
- Wuer 导入的格式、版权和部分 schema 检查尚未全部通过；没有大范围格式化供应源码来掩盖来源差异。

## 来源追踪（不再有历史备份）

原整合前备份已于 2026-11-23 按用户明确要求删除。原文件 SHA256 曾为 4b815afbd79d0a4c8d2eac33f2ac436eb2f429b8e1924fd3f2a6759fc579c332，此值仅是历史证据。

初始 342 个文件的迁移与哈希见 wuer_import_manifest.json；地图项随后由 r2027_map_reset.json 记录删除；历史归档和备份删除见 development_cleanup.json。正式实现、许可和运行所需资源保留，Git 暂存区未重置，未创建提交或修改身份。
