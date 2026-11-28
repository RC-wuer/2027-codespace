/**
 * @file bridge.hpp
 * @brief 桥接节点头文件
 */

#ifndef BRIDGE_BRIDGE_HPP
#define BRIDGE_BRIDGE_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "interfaces_vis/msg/to_stm32.hpp"
#include "interfaces_vis/msg/from_stm32.hpp"
#include "interfaces_vis/msg/light.hpp"
#include "interfaces_vis/msg/vis_control.hpp"
#include "interfaces_vis/msg/stop_control.hpp"
#include "interfaces_vis/msg/control_callback.hpp"
#include "interfaces_vis/srv/set_channel.hpp"
#include "interfaces_vis/srv/set_vis_control.hpp"
#include "interfaces_vis/srv/send_control_callback.hpp"
#include "interfaces_vis/srv/set_stop_control.hpp"
#include "interfaces_vis/shared_constants.hpp"

namespace bridge
{

    class MainBridge : public rclcpp::Node
    {
    public:
        explicit MainBridge(const rclcpp::NodeOptions &options);
        ~MainBridge();

    private:
        size_t rtt_count_;
        double rtt_min_ms_, rtt_max_ms_, rtt_sum_ms_;

        void SetChannel(int8_t channel);

        // 速度命令: nav2 (channel 0) / simple_movement (channel 1) / visual_servo (channel 3)
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_lidar_cmd_vel_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_vision_cmd_vel_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_visual_servo_cmd_vel_;

        // mapper / vision 控制位 (cmd_vel_channel / arm_action / move_z / connect_r1 / climb_r1)
        rclcpp::Subscription<interfaces_vis::msg::VisControl>::SharedPtr sub_vis_control_;

        // 急停开关 (main_node → bridge)
        rclcpp::Subscription<interfaces_vis::msg::StopControl>::SharedPtr sub_stop_control_;

        // Service servers — 外部精确触发
        rclcpp::Service<interfaces_vis::srv::SetChannel>::SharedPtr srv_set_channel_;
        rclcpp::Service<interfaces_vis::srv::SetVisControl>::SharedPtr srv_set_vis_control_;
        rclcpp::Service<interfaces_vis::srv::SendControlCallback>::SharedPtr srv_send_control_callback_;
        rclcpp::Service<interfaces_vis::srv::SetStopControl>::SharedPtr srv_set_stop_control_;

        // light 插件 → bridge
        rclcpp::Subscription<interfaces_vis::msg::Light>::SharedPtr sub_light_;

        // 下行: bridge → stm32
        rclcpp::Publisher<interfaces_vis::msg::ToSTM32>::SharedPtr to_stm32_tx_;
        // 上行: stm32 → bridge
        rclcpp::Subscription<interfaces_vis::msg::FromSTM32>::SharedPtr from_stm32_rx_;

        // bridge → 上游消费者
        rclcpp::Publisher<interfaces_vis::msg::ControlCallback>::SharedPtr pub_control_callback_;

        // 边沿检测: 只转发 0→1 的 action_success
        int8_t prev_action_success_ = 0;

        // 缓存
        geometry_msgs::msg::Twist lidar_msg_;
        geometry_msgs::msg::Twist vision_msg_;
        geometry_msgs::msg::Twist visual_servo_msg_;
        geometry_msgs::msg::Twist send_msg_;
        interfaces_vis::msg::VisControl vis_control_msg_;
        interfaces_vis::msg::StopControl stop_control_msg_;
        interfaces_vis::msg::Light light_msg_;
        interfaces_vis::msg::ToSTM32 stm32_tx_msg_;

        // 时钟
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Time last_lidar_time_;
        rclcpp::Time last_vision_time_;
        rclcpp::Time last_visual_servo_time_;
        rclcpp::Time last_vis_control_time_;
        rclcpp::Time last_stop_control_time_;
        rclcpp::Time last_light_time_;

        // 参数
        double timeout_sec_;
        double sent_freq_;
        int8_t cmd_vel_channel_;

        // 回调
        void LidarCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
        void VisionCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
        void VisualServoCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
        void VisControlCallback(const interfaces_vis::msg::VisControl::SharedPtr msg);
        void StopControlCallback(const interfaces_vis::msg::StopControl::SharedPtr msg);
        void LightCallback(const interfaces_vis::msg::Light::SharedPtr msg);
        void FromStm32Callback(const interfaces_vis::msg::FromSTM32::SharedPtr msg);
        void TimerCallback();

        // Service callbacks
        void SetChannelCallback(
            const interfaces_vis::srv::SetChannel::Request::SharedPtr req,
            interfaces_vis::srv::SetChannel::Response::SharedPtr res);
        void SetVisControlCallback(
            const interfaces_vis::srv::SetVisControl::Request::SharedPtr req,
            interfaces_vis::srv::SetVisControl::Response::SharedPtr res);
        void SendControlCallbackCallback(
            const interfaces_vis::srv::SendControlCallback::Request::SharedPtr req,
            interfaces_vis::srv::SendControlCallback::Response::SharedPtr res);
        void SetStopControlCallback(
            const interfaces_vis::srv::SetStopControl::Request::SharedPtr req,
            interfaces_vis::srv::SetStopControl::Response::SharedPtr res);
    };

    namespace message_converter
    {
        // channel: 0=nav2, 1=simple, 2=stop, 3=vision
        void SelectChannel(const geometry_msgs::msg::Twist &lidar_msg,
                           const geometry_msgs::msg::Twist &vision_msg,
                           const geometry_msgs::msg::Twist &visual_servo_msg,
                           geometry_msgs::msg::Twist &send_msg,
                           int8_t channel);

        void PackDownlink(const geometry_msgs::msg::Twist &send_msg,
                          const interfaces_vis::msg::Light &light_msg,
                          const interfaces_vis::msg::VisControl &vis_control_msg,
                          interfaces_vis::msg::ToSTM32 &stm32_tx_msg);
    }
};

#endif
