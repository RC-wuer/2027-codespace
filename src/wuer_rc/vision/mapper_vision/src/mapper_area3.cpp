#include <cmath>
#include <iostream>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <interfaces_vis/msg/map_area3.hpp>
#include <interfaces_vis/msg/detail_points_msg.hpp>
#include <interfaces_vis/shared_constants.hpp>

/**
 * @brief 单点坐标结构
 */
struct TargetPoint
{
    float x;
    float y;
    float yaw;  // deg
};

/**
 * @brief 区域3 目标点组坐标解析
 *
 * 三种情况各对应一组点（每组2个点，y分别为-1000和-1400），共6个点。
 * x 沿用原三个 target 的 x 值，yaw 保持 90°（红队）/-90°（蓝队）。
 *
 * @param target_id  目标编号 (1/2/3, 由 target_decision 返回)
 * @param is_red     true=红队, false=蓝队
 * @return std::vector<TargetPoint> 该组的所有目标点
 */
std::vector<TargetPoint> get_target_group(int target_id, bool is_red)
{
    std::vector<TargetPoint> group;
    if (is_red) {
        // 红区: 接近点(y=-1500) → 近点(y=-1000) → 远点(y=-1400)
        switch (target_id) {
            case 1:
                group.push_back({10210, -1630, 90});  // 接近点, action=0
                group.push_back({10210, -1130, 90});
                group.push_back({10210, -1530, 90});
                break;
            case 2:
                group.push_back({10750, -1630, 90});  // 接近点, action=0
                group.push_back({10750, -1130, 90});
                group.push_back({10750, -1530, 90});
                break;
            case 3:
                group.push_back({11290, -1630, 90});  // 接近点, action=0
                group.push_back({11290, -1130, 90});
                group.push_back({11290, -1530, 90});
                break;
        }
    } else {
        // 蓝区: 接近点(y=1500) → 近点(y=1000) → 远点(y=1400)
        switch (target_id) {
            case 1:
                group.push_back({10210, 1630, -90});  // 接近点, action=0
                group.push_back({10210, 1130, -90});
                group.push_back({10210, 1530, -90});
                break;
            case 2:
                group.push_back({10750, 1630, -90});  // 接近点, action=0
                group.push_back({10750, 1130, -90});
                group.push_back({10750, 1530, -90});
                break;
            case 3:
                group.push_back({11290, 1630, -90});  // 接近点, action=0
                group.push_back({11290, 1130, -90});
                group.push_back({11290, 1530, -90});
                break;
        }
    }
    return group;
}

/**
 * @brief 区域3 目标决策
 *
 * 3×3 网格布局:
 *   [0] [1] [2]
 *   [3] [4] [5]
 *   [6] [7] [8]
 *
 * block 值: -1=不可通行（敌方单位）, 1=R1（友方）, 0=空地
 * 逻辑: 从中心 [4] 开始, 按可通行性选择目标 (1/2/3)
 *
 * @param blocks 9 个 block 值
 * @return int 目标编号 (1/2/3, 0=地图错误)
 */
int target_decision(const int8_t blocks[9])
{
    if (blocks[4] == -1) {
        if (blocks[3] == -1) {
            if (blocks[5] == -1) {
                std::cerr << "地图错误！" << std::endl;
                return 0;
            } else {
                return 3;
            }
        } else if (blocks[5] == -1) {
            if (blocks[3] == -1) {
                std::cerr << "地图错误！" << std::endl;
                return 0;
            } else {
                return 1;
            }
        } else {
            if (blocks[6] == 1) {
                return 1;
            } else {
                return 3;
            }
        }
    } else {
        return 2;
    }
}

namespace mapper_vision
{

/**
 * @brief 区域3 路径规划插件节点
 *
 * 订阅 /map/area3 (MapArea3), 单点目标决策.
 * 发布 /mapper/detail_path_area3 (DetailPointsMSG, 单点路径).
 */
class MapperArea3 : public rclcpp::Node
{
public:
    explicit MapperArea3(const rclcpp::NodeOptions &options)
        : Node("mapper_area3", options)
    {
        namespace topic = interfaces_vis::constants::topic;
        map_sub_ = this->create_subscription<interfaces_vis::msg::MapArea3>(
            topic::MAP_AREA3, 10,
            std::bind(&MapperArea3::on_map, this, std::placeholders::_1));

        detail_points_pub_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            topic::MAPPER_DETAIL_PATH_AREA3,
            rclcpp::QoS(10).reliable().transient_local());

        RCLCPP_INFO(this->get_logger(), "mapper_area3 ready");
    }

private:
    /**
     * @brief 收到 /map/area3 消息: 决策目标 → 查坐标组 → 发布多点路径
     *
     * 每种情况对应一组点（红队每组2个点: y=-1000, y=-1400），
     * 每个点带一个尾随点（action=0, 相反方向）。
     *
     * @param msg 区域3 地图 (9 个 int8 + is_red)
     */
    void on_map(const interfaces_vis::msg::MapArea3::SharedPtr msg)
    {
        bool is_red = msg->is_red;

        // 目标决策
        int tid = target_decision(msg->map.data());
        if (tid == 0) {
            RCLCPP_ERROR(this->get_logger(), "Area3: invalid map, no target");
            return;
        }

        // 查物理坐标组
        auto targets = get_target_group(tid, is_red);

        interfaces_vis::msg::DetailPointsMSG out_msg;
        int point_id = 0;

        for (const auto &t : targets)
        {
            // y=±1130: 主点action(RELEASE_BLOCK); 其余: action=0
            bool is_main = (std::abs(t.y) == 1130);
            bool is_approach = (std::abs(t.y) == 1630);  // 接近点不加 trail

            // 构建目标点
            interfaces_vis::msg::DetailPoints dp;
            dp.area       = 3;
            dp.floor      = 0;
            dp.step       = 0;
            dp.rel_x      = t.x;
            dp.rel_y      = t.y;
            dp.rel_yaw    = t.yaw * M_PI / 180.0f;
            dp.point_type = tid;   // 目标编号
            dp.point_id   = point_id++;
            dp.action     = is_main
                ? static_cast<int8_t>(interfaces_vis::constants::ActionCode::RELEASE_BLOCK)
                : 0;
            dp.height     = 0;

            out_msg.detail_points.push_back(dp);

            // 接近点不需要尾随点，直接继续
            if (is_approach) continue;

            // 尾随点: action=0, 相反方向
            interfaces_vis::msg::DetailPoints dp_trail = dp;
            dp_trail.action = 0;
            float yaw_opposite = t.yaw + 180.0f;
            if (yaw_opposite > 180.0f) yaw_opposite -= 360.0f;
            dp_trail.rel_yaw = yaw_opposite * M_PI / 180.0f;

            out_msg.detail_points.push_back(dp_trail);
        }

        detail_points_pub_->publish(out_msg);

        RCLCPP_INFO(this->get_logger(),
            "Area3 planned: target=%d group_size=%zu (team=%s)",
            tid, targets.size(), is_red ? "RED" : "BLUE");
    }

    rclcpp::Subscription<interfaces_vis::msg::MapArea3>::SharedPtr map_sub_;
    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_points_pub_;
};

}  // namespace mapper_vision

RCLCPP_COMPONENTS_REGISTER_NODE(mapper_vision::MapperArea3)
