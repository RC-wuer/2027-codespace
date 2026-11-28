#include "wuer_config/paths.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <interfaces_vis/msg/detail_points_msg.hpp>
#include <interfaces_vis/shared_constants.hpp>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>

namespace mapper_vision
{

namespace topic = interfaces_vis::constants::topic;

class MapperMain : public rclcpp::Node
{
public:
    explicit MapperMain(const rclcpp::NodeOptions &options)
        : Node("mapper_main", options)
    {
        this->declare_parameter<bool>("is_red", true);
        this->declare_parameter<std::string>("yaml_config_path", "");

        // 从 mapper_vision.yaml 读 is_red (防 node_server 参数泄漏)
        try {
            std::string yp = this->get_parameter("yaml_config_path").as_string();
            if (yp.empty() || yp.find("init_node") != std::string::npos) {
                yp = wuer_config::config_path("mapper_vision.yaml");
            }
            auto root = YAML::LoadFile(yp)["mapper_vision"];
            if (root["is_red"]) {
                bool yr = root["is_red"].as<bool>();
                this->set_parameter(rclcpp::Parameter("is_red", yr));
            }
        } catch (...) {}

        bool is_red = this->get_parameter("is_red").as_bool();

        pub_a1_to_a2_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            topic::MAPPER_DETAIL_PATH_AREA1_TO_AREA2,
            rclcpp::QoS(10).reliable().transient_local());
        pub_a2_to_a3_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            topic::MAPPER_DETAIL_PATH_AREA2_TO_AREA3,
            rclcpp::QoS(10).reliable().transient_local());
        pub_a3_to_finish_ = this->create_publisher<interfaces_vis::msg::DetailPointsMSG>(
            topic::MAPPER_DETAIL_PATH_AREA3_TO_FINISH,
            rclcpp::QoS(10).reliable().transient_local());

        load_and_publish(is_red);
        RCLCPP_INFO(this->get_logger(), "mapper_main ready (team=%s)", is_red ? "RED" : "BLUE");
    }

private:
    // special_blue 覆盖: {yaw: float, y: float} 按段名→点id 索引
    struct BlueOverride { float y; float yaw; bool has_y; bool has_yaw; };

    using SegmentBlueMap = std::unordered_map<int, BlueOverride>;

    void load_and_publish(bool is_red)
    {
        try {
            std::string yaml_path = this->get_parameter("yaml_config_path").as_string();
            if (yaml_path.empty() || yaml_path.find("init_node") != std::string::npos) {
                yaml_path = wuer_config::config_path("mapper_main.yaml");
            }
            YAML::Node config = YAML::LoadFile(yaml_path);
            auto root = config["mapper_main"];

            auto spec = root["special_blue"];
            std::unordered_map<std::string, SegmentBlueMap> blue_overrides;
            if (spec) {
                for (const auto &seg_entry : spec) {
                    std::string seg_name = seg_entry.first.as<std::string>();
                    SegmentBlueMap seg_map;
                    for (const auto &pt_entry : seg_entry.second) {
                        int pid = pt_entry.first.as<int>();
                        BlueOverride ov{};
                        ov.has_y   = pt_entry.second["y"].IsDefined();
                        ov.has_yaw = pt_entry.second["yaw"].IsDefined();
                        if (ov.has_y)   ov.y   = pt_entry.second["y"].as<float>();
                        if (ov.has_yaw) ov.yaw = pt_entry.second["yaw"].as<float>();
                        seg_map[pid] = ov;
                    }
                    blue_overrides[seg_name] = seg_map;
                }
            }

            publish_segment(root["area1_to_area2"], "area1_to_area2",
                            is_red, 0, pub_a1_to_a2_, blue_overrides);
            publish_segment(root["area2_to_area3"], "area2_to_area3",
                            is_red, 0, pub_a2_to_a3_, blue_overrides);
            publish_segment(root["area3_to_finish"], "area3_to_finish",
                            is_red, 0, pub_a3_to_finish_, blue_overrides);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load mapper_main.yaml: %s", e.what());
        }
    }

    void publish_segment(const YAML::Node &seg, const std::string &seg_name,
                         bool is_red, int area,
                         const rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr &pub,
                         const std::unordered_map<std::string, SegmentBlueMap> &blue_overrides)
    {
        if (!seg || !seg.IsSequence()) {
            RCLCPP_WARN(this->get_logger(), "Segment '%s' missing or not a sequence", seg_name.c_str());
            return;
        }

        interfaces_vis::msg::DetailPointsMSG msg;

        auto it_spec = blue_overrides.find(seg_name);

        for (const auto &pt : seg) {
            interfaces_vis::msg::DetailPoints dp;
            dp.area  = area;
            dp.floor = 0;

            fill_point(pt, dp);

            if (!is_red) {
                dp.rel_y   = -dp.rel_y;
                dp.rel_yaw = -dp.rel_yaw;

                // 查 special_blue 覆盖
                if (it_spec != blue_overrides.end()) {
                    int pid = pt["id"] ? pt["id"].as<int>() : -1;
                    auto it_pt = it_spec->second.find(pid);
                    if (it_pt != it_spec->second.end()) {
                        const auto &ov = it_pt->second;
                        if (ov.has_y)   dp.rel_y   = ov.y;
                        if (ov.has_yaw) dp.rel_yaw = ov.yaw * M_PI / 180.0;
                    }
                }
            }

            msg.detail_points.push_back(dp);
        }

        pub->publish(msg);
    }

    void fill_point(const YAML::Node &src, interfaces_vis::msg::DetailPoints &dp)
    {
        dp.rel_x      = src["x"].as<float>();
        dp.rel_y      = src["y"].as<float>();
        dp.rel_yaw    = src["yaw"].as<float>() * M_PI / 180.0;
        dp.action     = src["action"] ? src["action"].as<int>() : 0;
        dp.point_type = src["point_type"] ? src["point_type"].as<int>() : 0;
        dp.point_id   = src["point_id"] ? src["point_id"].as<int>() : 0;
        dp.step       = src["step"] ? src["step"].as<int>() : 0;
        dp.height     = src["height"] ? src["height"].as<int>() : 0;
    }

    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr pub_a1_to_a2_;
    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr pub_a2_to_a3_;
    rclcpp::Publisher<interfaces_vis::msg::DetailPointsMSG>::SharedPtr pub_a3_to_finish_;
};

}  // namespace mapper_vision

RCLCPP_COMPONENTS_REGISTER_NODE(mapper_vision::MapperMain)
