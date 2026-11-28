#include <cmath>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <interfaces_vis/msg/map_area1.hpp>
#include <interfaces_vis/msg/detail_points_msg.hpp>
#include <interfaces_vis/shared_constants.hpp>

/**
 * @brief 区域1 目标点坐标解析 (你来填)
 *
 * @param target_id  目标编号 (1/2/3/4/5/6, 由 target_decision 返回)
 * @param is_red     true=红队, false=蓝队
 * @param[out] x     物理坐标 x (mm)
 * @param[out] y     物理坐标 y (mm)
 * @param[out] yaw   朝向角 (deg, -180 ~ 180)
 */
void get_target_coords(int target_id, bool is_red, float &x, float &y, float &yaw)
{
    // TODO: 填入实际坐标
    if (is_red) {
        switch (target_id) {
            case 1: x = 450; y = -850; yaw = 90; break;
            case 2: x = 650; y = -850; yaw = 90; break;
            case 3: x = 850; y = -850; yaw = 90; break;
            case 4: x = 1050; y = -850; yaw = 90; break;
            case 5: x = 1250; y = -850; yaw = 90; break;
            case 6: x = 1450; y = -850; yaw = 90; break;
        }
    } else {
        switch (target_id) {
            case 1: x = 450; y = 850; yaw = -90; break;
            case 2: x = 650; y = 850; yaw = -90; break;
            case 3: x = 850; y = 850; yaw = -90; break;
            case 4: x = 1050; y = 850; yaw = -90; break;
            case 5: x = 1250; y = 850; yaw = -90; break;
            case 6: x = 1450; y = 850; yaw = -90; break;
        }
    }
}

/**
 * @brief 区域1 目标决策
 *
 * 6格单线布局:
 *   [0]
 *   [1]
 *   [2]
 *   [3]
 *   [4]
 *   [5]    
 * block 值: 1=目标, 0=不可取
 * 按照map布局选择目标 (1/2/3/4/5/6)
 *
 * @param blocks 6 个 block 值
 * @return int 目标编号 (1/2/3/4/5/6, 0=地图错误)
 */
int target_decision(const int8_t blocks[6])
{
    for(int i = 0; i < 6; i++) {
        if(blocks[i] == 1) {
            return i + 1;
        }
    }
    std::cerr << "地图错误！(空地图)" << std::endl;
    return 0;
}

namespace mapper_vision
{

/**
 * @brief 区域1 路径规划插件节点
 *
 * 订阅 /map/area1 (MapArea1), 单点目标决策.
 * 发布 /mapper/detail_path_area1 (DetailPointsMSG, 单点路径).
 */
class MapperArea1 : public rclcpp::Node
{
public:
    explicit MapperArea1(const rclcpp::NodeOptions &options)
        : Node("mapper_area1", options)
    {
        namespace topic = interfaces_vis::constants::topic;
        map_sub_ = this->create_subscription<interfaces_vis::msg::MapArea1>(
            topic::MAP_AREA1, 10,
            std::bind(&MapperArea1::on_map, this, std::placeholders::_1));

        detail_points_pub_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            topic::MAPPER_DETAIL_PATH_AREA1,
            rclcpp::QoS(10).reliable().transient_local());

        RCLCPP_INFO(this->get_logger(), "mapper_area1 ready");
    }

private:
    /**
     * @brief 收到 /map/area1 消息: 决策目标 → 查坐标 → 发布单点路径
     *
     * @param msg 区域1 地图 (6 个 int8 + is_red)
     */
    void on_map(const interfaces_vis::msg::MapArea1::SharedPtr msg)
    {
        bool is_red = msg->is_red;

        // 目标决策
        int tid = target_decision(msg->map.data());
        if (tid == 0) {
            RCLCPP_ERROR(this->get_logger(), "Area1: invalid map, no target");
            return;
        }

        // 查物理坐标
        float x, y, yaw;
        get_target_coords(tid, is_red, x, y, yaw);

        // 构建单点路径
        interfaces_vis::msg::DetailPoints dp;
        dp.area       = 1;
        dp.floor      = 0;
        dp.step       = 0;
        dp.rel_x      = x;
        dp.rel_y      = y;
        dp.rel_yaw    = yaw * M_PI / 180.0f;
        dp.point_type = tid;   // 目标编号
        dp.point_id   = 0;
        dp.action     = static_cast<int8_t>(interfaces_vis::constants::ActionCode::GRAB_WEAPON);
        dp.height     = 0;

        // 尾随点: action=0, 相反方向
        interfaces_vis::msg::DetailPoints dp_trail = dp;
        dp_trail.action = 0;
        float yaw_opposite = yaw + 180.0f;
        if (yaw_opposite > 180.0f) yaw_opposite -= 360.0f;
        dp_trail.rel_yaw = yaw_opposite * M_PI / 180.0f;

        interfaces_vis::msg::DetailPointsMSG out_msg;
        out_msg.detail_points.push_back(dp);
        out_msg.detail_points.push_back(dp_trail);

        detail_points_pub_->publish(out_msg);

        RCLCPP_INFO(this->get_logger(),
            "Area1 planned: target=%d x=%.1f y=%.1f yaw=%.2f (team=%s)",
            tid, x, y, yaw, is_red ? "RED" : "BLUE");
    }

    rclcpp::Subscription<interfaces_vis::msg::MapArea1>::SharedPtr map_sub_;
    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_points_pub_;
};

}  // namespace mapper_vision

RCLCPP_COMPONENTS_REGISTER_NODE(mapper_vision::MapperArea1)
