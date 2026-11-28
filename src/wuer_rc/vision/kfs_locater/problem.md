# kfs_locater.cpp 问题清单

## 已解决
- `line_max_distance` 空函数 → 改写为 `line_distance`
- `ColorModeCtrl` 闭运算 → 保留（用户决定）
- `ImagePreProcesser` 流程 → 顺序已调整为: GaussianBlur → BGR2HSV → 分离通道 → ColorModeCtrl → SV过滤 → HueChannelConnector → 掩膜过滤
- FeaturesDetector 空函数 → 全部实现（line_grouper, merge_with_pca, group_with_pca, group_with_ransac, filter_lines_by_mask 等）
- PointsProcessor 合并到 FeaturesDetector
- RANSAC 参数加入 YAML
- ImageFilterWithBannedArea 语义修正 → 与 2.py 一致（掩膜区域置0）
- ImageProcessor 静态配置 → 改为引用传递，通过构造函数传入

---

## 待解决

### 1. KfsLocator 空壳
**位置**：第323行
```cpp
class KfsLocator : public rclcpp::Node
{
};
```

**需要实现**：
- 订阅 /camera_info（连续3次验证内参 fx,fy,cx,cy）
  → 验证通过后写入 `config_.pose_config_.fx/y/cx/cy`
- 订阅 /image_raw（第一帧）
  → 从 header 获取分辨率，写入 `config_.camera_config_.camera_width/height`
- 状态机：WAITING_CAMERA_INFO → RUNNING → 检测到空白图像 → 回到 WAITING
- 发布 /kfs_pose
- 发布 /kfs_debug_image
- 调用 ImageProcessor + FeaturesDetector 处理
- 调用 error_client_ 向 /error_handle 发送错误

**摄像头信息处理流程**：
```
订阅 /camera_info:
  → 连续3次验证 fx,fy,cx,cy 有效且一致
  → 存入 config_.pose_config_

订阅 /image_raw (第一帧):
  → 从 header 获取分辨率
  → 写入 config_.camera_config_.camera_width/height
  → 之后只处理图像，不更新分辨率
```

**注意**：
- 构造函数必须是 `KfsLocator(const rclcpp::NodeOptions &options)`
- 需要 include thread、sensor_msgs、cv_bridge
- CameraConfig 结构体需支持 width/height 写入

---

### 2. 静态 ThresholdConfig
**位置**：第256行
```cpp
static ThresholdConfig threshold_config;
```

**状态**：✅ 已解决（ImageProcessor 改为引用传递）

---

### 3. 重复 #include <vector>
**状态**：✅ 已解决

---

### 4. ImageProcessor 缓存管理混乱
**位置**：第379-406行

**状态**：❌ 未解决

---

### 5. vision_control 需要配置固定变换链
**说明**：kfs_locater 只发布 target → camera 的实时 TF

vision_control 需要知道：
- camera → gripper（固定变换）
- gripper → base（固定变换）

**需要修改 vision_control**，添加这两个固定变换的配置，并在 TF 链中使用。

---

### 6. KfsLocator 需要的头文件
```cpp
#include <thread>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
```

---

## 优先级建议

| 优先级 | 问题 | 理由 |
|--------|------|------|
| P0 | KfsLocator 空壳 | 无法运行 |
| P1 | vision_control 固定变换配置 | 影响 TF 链完整性 |
| P2 | ImageProcessor 缓存管理 | 长期维护 |

