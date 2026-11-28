#include "light/light.hpp"
#include "interfaces_vis/shared_constants.hpp"
#include <rclcpp_components/register_node_macro.hpp>

namespace light
{

namespace topic = interfaces_vis::constants::topic;
namespace service = interfaces_vis::constants::service;
using interfaces_vis::constants::CmdVelChannel;

LightNode::LightNode(const rclcpp::NodeOptions &options)
    : Node("light", options)
{
    pub_ = this->create_publisher<interfaces_vis::msg::Light>(topic::LIGHT, 10);

    srv_ = this->create_service<interfaces_vis::srv::SetLight>(
        service::LIGHT_SET,
        std::bind(&LightNode::set_light_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    sub_vis_control_ = this->create_subscription<interfaces_vis::msg::VisControl>(
        topic::VIS_CONTROL, 10,
        std::bind(&LightNode::on_vis_control, this, std::placeholders::_1));

    sub_stop_control_ = this->create_subscription<interfaces_vis::msg::StopControl>(
        topic::MAIN_STOP_CONTROL, 10,
        std::bind(&LightNode::on_stop_control, this, std::placeholders::_1));

    republish();

    RCLCPP_INFO(this->get_logger(),
        "light ready (base=%d, overlay=%d when stop_active)",
        base_color_, STOP_OVERLAY_COLOR);
}

bool LightNode::stop_active() const
{
    return emergency_stop_ || cmd_vel_channel_ == static_cast<int8_t>(CmdVelChannel::STOP);
}

void LightNode::republish()
{
    auto msg = interfaces_vis::msg::Light();
    msg.light_color = stop_active() ? STOP_OVERLAY_COLOR : base_color_;
    pub_->publish(msg);
}

void LightNode::set_light_callback(
    const interfaces_vis::srv::SetLight::Request::SharedPtr request,
    interfaces_vis::srv::SetLight::Response::SharedPtr response)
{
    base_color_ = request->light_color;
    republish();
    response->success = true;
    RCLCPP_INFO(this->get_logger(),
        "base_color set to %d (effective=%d)",
        base_color_, stop_active() ? STOP_OVERLAY_COLOR : base_color_);
}

void LightNode::on_vis_control(const interfaces_vis::msg::VisControl::SharedPtr msg)
{
    bool was_stop = stop_active();
    cmd_vel_channel_ = msg->cmd_vel_channel;
    bool is_stop = stop_active();
    if (was_stop != is_stop) {
        republish();
    }
}

void LightNode::on_stop_control(const interfaces_vis::msg::StopControl::SharedPtr msg)
{
    bool was_stop = stop_active();
    emergency_stop_ = msg->stop;
    bool is_stop = stop_active();
    if (was_stop != is_stop) {
        republish();
    }
}

}  // namespace light

RCLCPP_COMPONENTS_REGISTER_NODE(light::LightNode)
