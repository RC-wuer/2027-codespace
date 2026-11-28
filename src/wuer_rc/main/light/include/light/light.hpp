#ifndef LIGHT_LIGHT_HPP
#define LIGHT_LIGHT_HPP

#include <rclcpp/rclcpp.hpp>
#include <interfaces_vis/msg/light.hpp>
#include <interfaces_vis/msg/vis_control.hpp>
#include <interfaces_vis/msg/stop_control.hpp>
#include <interfaces_vis/srv/set_light.hpp>

namespace light
{

// 停止条件下颜色覆盖值
constexpr int8_t STOP_OVERLAY_COLOR = 8;

class LightNode : public rclcpp::Node
{
public:
    explicit LightNode(const rclcpp::NodeOptions &options);

private:
    void set_light_callback(
        const interfaces_vis::srv::SetLight::Request::SharedPtr request,
        interfaces_vis::srv::SetLight::Response::SharedPtr response);

    void on_vis_control(const interfaces_vis::msg::VisControl::SharedPtr msg);
    void on_stop_control(const interfaces_vis::msg::StopControl::SharedPtr msg);
    void republish();
    bool stop_active() const;

    rclcpp::Service<interfaces_vis::srv::SetLight>::SharedPtr srv_;
    rclcpp::Publisher<interfaces_vis::msg::Light>::SharedPtr pub_;
    rclcpp::Subscription<interfaces_vis::msg::VisControl>::SharedPtr sub_vis_control_;
    rclcpp::Subscription<interfaces_vis::msg::StopControl>::SharedPtr sub_stop_control_;

    int8_t base_color_ = 0;
    int8_t cmd_vel_channel_ = 0;   // 来自 /vis_control
    bool   emergency_stop_ = false; // 来自 /main/stop_control
};

}  // namespace light

#endif
