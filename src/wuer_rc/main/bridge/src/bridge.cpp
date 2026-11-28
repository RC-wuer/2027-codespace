/**
 * @file bridge.cpp
 * @brief 桥接节点
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "interfaces_vis/msg/to_stm32.hpp"
#include "interfaces_vis/msg/from_stm32.hpp"
#include "interfaces_vis/msg/light.hpp"
#include "interfaces_vis/msg/vis_control.hpp"
#include "interfaces_vis/msg/stop_control.hpp"
#include "interfaces_vis/msg/control_callback.hpp"
#include "interfaces_vis/shared_constants.hpp"
#include "bridge/bridge.hpp"
#include <chrono>
#include <rclcpp_components/register_node_macro.hpp>


namespace bridge
{
    static const geometry_msgs::msg::Twist empty_twist_;

        using interfaces_vis::constants::CmdVelChannel;
    namespace topic = interfaces_vis::constants::topic;
    namespace service = interfaces_vis::constants::service;

    static const char *channel_name(int8_t c) {
        switch (static_cast<CmdVelChannel>(c)) {
        case CmdVelChannel::NAV2:   return "NAV2";
        case CmdVelChannel::SIMPLE: return "SIMPLE";
        case CmdVelChannel::STOP:   return "STOP(zero)";
        case CmdVelChannel::VISION: return "VISION";
        default: return "UNKNOWN";
        }
    }

    MainBridge::MainBridge(const rclcpp::NodeOptions &options) : Node("main_bridge", options)
    {
        this->declare_parameter<double>("timeout_sec", 0.3);
        this->declare_parameter<double>("sent_freq", 10.0);
        this->declare_parameter<int>("initial_channel", 0);

        rtt_count_ = 0;
        rtt_min_ms_ = 1e9;
        rtt_max_ms_ = 0.0;
        rtt_sum_ms_ = 0.0;

        timeout_sec_ = this->get_parameter("timeout_sec").as_double();
        sent_freq_ = this->get_parameter("sent_freq").as_double();
        cmd_vel_channel_ = static_cast<int8_t>(
            this->get_parameter("initial_channel").as_int());

        lidar_msg_ = geometry_msgs::msg::Twist();
        vision_msg_ = geometry_msgs::msg::Twist();
        visual_servo_msg_ = geometry_msgs::msg::Twist();
        send_msg_ = geometry_msgs::msg::Twist();
        vis_control_msg_ = interfaces_vis::msg::VisControl();
        vis_control_msg_.cmd_vel_channel = cmd_vel_channel_;
        stop_control_msg_ = interfaces_vis::msg::StopControl();
        light_msg_ = interfaces_vis::msg::Light();
        stm32_tx_msg_ = interfaces_vis::msg::ToSTM32();

        sub_lidar_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            topic::NAV_CMD_VEL, 10,
            std::bind(&MainBridge::LidarCmdCallback, this, std::placeholders::_1));
        sub_vision_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            topic::SIMPLE_CMD_VEL, 10,
            std::bind(&MainBridge::VisionCmdCallback, this, std::placeholders::_1));
        sub_visual_servo_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            topic::VISION_CMD_VEL, 10,
            std::bind(&MainBridge::VisualServoCmdCallback, this, std::placeholders::_1));
        sub_vis_control_ = this->create_subscription<interfaces_vis::msg::VisControl>(
            topic::VIS_CONTROL, 10,
            std::bind(&MainBridge::VisControlCallback, this, std::placeholders::_1));
        sub_stop_control_ = this->create_subscription<interfaces_vis::msg::StopControl>(
            topic::MAIN_STOP_CONTROL, 10,
            std::bind(&MainBridge::StopControlCallback, this, std::placeholders::_1));
        sub_light_ = this->create_subscription<interfaces_vis::msg::Light>(
            topic::LIGHT, 10,
            std::bind(&MainBridge::LightCallback, this, std::placeholders::_1));
        from_stm32_rx_ = this->create_subscription<interfaces_vis::msg::FromSTM32>(
            topic::STM32, 10,
            std::bind(&MainBridge::FromStm32Callback, this, std::placeholders::_1));

        to_stm32_tx_ = this->create_publisher<interfaces_vis::msg::ToSTM32>(topic::BRIDGE_STM32, 10);
        pub_control_callback_ = this->create_publisher<interfaces_vis::msg::ControlCallback>(
            topic::CONTROL_CALLBACK, 10);

        srv_set_channel_ = this->create_service<interfaces_vis::srv::SetChannel>(
            service::SET_CHANNEL,
            std::bind(&MainBridge::SetChannelCallback, this, std::placeholders::_1, std::placeholders::_2));
        srv_set_vis_control_ = this->create_service<interfaces_vis::srv::SetVisControl>(
            service::SET_VIS_CONTROL,
            std::bind(&MainBridge::SetVisControlCallback, this, std::placeholders::_1, std::placeholders::_2));
        srv_send_control_callback_ = this->create_service<interfaces_vis::srv::SendControlCallback>(
            service::SEND_CONTROL_CALLBACK,
            std::bind(&MainBridge::SendControlCallbackCallback, this, std::placeholders::_1, std::placeholders::_2));
        srv_set_stop_control_ = this->create_service<interfaces_vis::srv::SetStopControl>(
            service::SET_STOP_CONTROL,
            std::bind(&MainBridge::SetStopControlCallback, this, std::placeholders::_1, std::placeholders::_2));

        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / sent_freq_),
            std::bind(&MainBridge::TimerCallback, this));
    }

    MainBridge::~MainBridge() {}

    void MainBridge::SetChannel(int8_t channel)
    {
        if (cmd_vel_channel_ != channel) {
            RCLCPP_INFO(this->get_logger(), "Channel switched: %s -> %s",
                        channel_name(cmd_vel_channel_), channel_name(channel));
            cmd_vel_channel_ = channel;
        }
    }

    void MainBridge::LidarCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        lidar_msg_ = *msg;
        last_lidar_time_ = this->now();
    }

    void MainBridge::VisionCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        vision_msg_ = *msg;
        last_vision_time_ = this->now();
    }

    void MainBridge::VisualServoCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        visual_servo_msg_ = *msg;
        last_visual_servo_time_ = this->now();
    }

    void MainBridge::VisControlCallback(const interfaces_vis::msg::VisControl::SharedPtr msg)
    {
        vis_control_msg_ = *msg;
        SetChannel(vis_control_msg_.cmd_vel_channel);
        last_vis_control_time_ = this->now();
    }

    void MainBridge::StopControlCallback(const interfaces_vis::msg::StopControl::SharedPtr msg)
    {
        bool changed = (stop_control_msg_.stop != msg->stop);
        stop_control_msg_ = *msg;
        last_stop_control_time_ = this->now();
        if (changed) {
            RCLCPP_WARN(this->get_logger(), "Emergency stop = %s",
                        msg->stop ? "ENGAGED" : "RELEASED");
        }
    }

    void MainBridge::LightCallback(const interfaces_vis::msg::Light::SharedPtr msg)
    {
        light_msg_ = *msg;
        last_light_time_ = this->now();
    }

    void MainBridge::FromStm32Callback(const interfaces_vis::msg::FromSTM32::SharedPtr msg)
    {
        auto now = std::chrono::system_clock::now();
        double now_sec = std::chrono::duration<double>(now.time_since_epoch()).count();
        double rtt_ms = (now_sec - msg->time) * 1000.0;

        rtt_count_++;
        rtt_sum_ms_ += rtt_ms;
        if (rtt_ms < rtt_min_ms_) rtt_min_ms_ = rtt_ms;
        if (rtt_ms > rtt_max_ms_) rtt_max_ms_ = rtt_ms;

        double avg = rtt_sum_ms_ / rtt_count_;
        RCLCPP_INFO(this->get_logger(),
                    "RTT stats (count=%zu): min=%.3f ms, max=%.3f ms, avg=%.3f ms",
                    rtt_count_, rtt_min_ms_, rtt_max_ms_, avg);

        if (msg->action_success != 0 && prev_action_success_ == 0) {
            auto cb = interfaces_vis::msg::ControlCallback();
            cb.action_success = msg->action_success;
            pub_control_callback_->publish(cb);
        }
        prev_action_success_ = msg->action_success;
    }

    void MainBridge::SetChannelCallback(
        const interfaces_vis::srv::SetChannel::Request::SharedPtr req,
        interfaces_vis::srv::SetChannel::Response::SharedPtr res)
    {
        vis_control_msg_.cmd_vel_channel = req->channel;
        SetChannel(req->channel);
        res->success = true;
        RCLCPP_INFO(this->get_logger(), "SetChannel service: channel=%d (%s)",
                    req->channel, channel_name(req->channel));
    }

    void MainBridge::SetVisControlCallback(
        const interfaces_vis::srv::SetVisControl::Request::SharedPtr req,
        interfaces_vis::srv::SetVisControl::Response::SharedPtr res)
    {
        vis_control_msg_.cmd_vel_channel = req->cmd_vel_channel;
        vis_control_msg_.arm_action      = req->arm_action;
        vis_control_msg_.move_z          = req->move_z;
        vis_control_msg_.connect_r1      = req->connect_r1;
        vis_control_msg_.climb_r1        = req->climb_r1;
        SetChannel(req->cmd_vel_channel);
        res->success = true;
        RCLCPP_INFO(this->get_logger(),
                    "SetVisControl service: ch=%d arm=%d mz=%d connect=%d climb=%d",
                    req->cmd_vel_channel, req->arm_action, req->move_z,
                    req->connect_r1, req->climb_r1);
    }

    void MainBridge::SendControlCallbackCallback(
        const interfaces_vis::srv::SendControlCallback::Request::SharedPtr req,
        interfaces_vis::srv::SendControlCallback::Response::SharedPtr res)
    {
        auto cb = interfaces_vis::msg::ControlCallback();
        cb.action_success = req->action_success;
        pub_control_callback_->publish(cb);
        res->success = true;
        RCLCPP_INFO(this->get_logger(), "SendControlCallback service: action_success=%d",
                    req->action_success);
    }

    void MainBridge::SetStopControlCallback(
        const interfaces_vis::srv::SetStopControl::Request::SharedPtr req,
        interfaces_vis::srv::SetStopControl::Response::SharedPtr res)
    {
        stop_control_msg_.stop = req->stop;
        res->success = true;
        RCLCPP_WARN(this->get_logger(), "SetStopControl service: stop=%s",
                    req->stop ? "ENGAGED" : "RELEASED");
    }

    void MainBridge::TimerCallback()
    {
        // 急停 OR mapper 指示 stop 档 → 通道强制 2
        int8_t effective_channel = cmd_vel_channel_;
        if (stop_control_msg_.stop) {
            effective_channel = static_cast<int8_t>(CmdVelChannel::STOP);
        }

        // 速度通道老消息冲刷: timeout 内没新消息就把缓存当零,避免 nav2/correction 停发后
        // bridge 继续用旧值打包导致车持续按上一帧速度运动
        auto now_ts = this->now();
        const geometry_msgs::msg::Twist zero;
        const geometry_msgs::msg::Twist *lidar_eff = &lidar_msg_;
        const geometry_msgs::msg::Twist *vision_eff = &vision_msg_;
        const geometry_msgs::msg::Twist *visual_servo_eff = &visual_servo_msg_;
        if (last_lidar_time_.nanoseconds() == 0 ||
            (now_ts - last_lidar_time_).seconds() > timeout_sec_) {
            lidar_eff = &zero;
        }
        if (last_vision_time_.nanoseconds() == 0 ||
            (now_ts - last_vision_time_).seconds() > timeout_sec_) {
            vision_eff = &zero;
        }
        if (last_visual_servo_time_.nanoseconds() == 0 ||
            (now_ts - last_visual_servo_time_).seconds() > timeout_sec_) {
            visual_servo_eff = &zero;
        }

        message_converter::SelectChannel(*lidar_eff, *vision_eff, *visual_servo_eff,
                                         send_msg_, effective_channel);
        message_converter::PackDownlink(send_msg_, light_msg_, vis_control_msg_, stm32_tx_msg_);

        auto now = std::chrono::system_clock::now();
        stm32_tx_msg_.time = std::chrono::duration<double>(now.time_since_epoch()).count();

        to_stm32_tx_->publish(stm32_tx_msg_);
    }

    void message_converter::SelectChannel(const geometry_msgs::msg::Twist &lidar_msg,
                                          const geometry_msgs::msg::Twist &vision_msg,
                                          const geometry_msgs::msg::Twist &visual_servo_msg,
                                          geometry_msgs::msg::Twist &send_msg,
                                          int8_t channel)
    {
        switch (static_cast<CmdVelChannel>(channel)) {
        case CmdVelChannel::NAV2:   send_msg = lidar_msg;  break;
        case CmdVelChannel::SIMPLE: send_msg = vision_msg; break;
        case CmdVelChannel::VISION: send_msg = visual_servo_msg; break;
        case CmdVelChannel::STOP:
        default:
            send_msg = empty_twist_;
            break;
        }
    }

    void message_converter::PackDownlink(const geometry_msgs::msg::Twist &send_msg,
                                         const interfaces_vis::msg::Light &light_msg,
                                         const interfaces_vis::msg::VisControl &vis_control_msg,
                                         interfaces_vis::msg::ToSTM32 &stm32_tx_msg)
    {
        stm32_tx_msg.linear_x  = send_msg.linear.x;
        stm32_tx_msg.linear_y  = send_msg.linear.y;
        stm32_tx_msg.angular_z = send_msg.angular.z;
        stm32_tx_msg.linear_z  = send_msg.linear.z;

        stm32_tx_msg.light_color = light_msg.light_color;

        stm32_tx_msg.arm_action = vis_control_msg.arm_action;
        stm32_tx_msg.move_z     = vis_control_msg.move_z;
        stm32_tx_msg.connect_r1 = vis_control_msg.connect_r1;
        stm32_tx_msg.climb_r1   = vis_control_msg.climb_r1;
    }
};

RCLCPP_COMPONENTS_REGISTER_NODE(bridge::MainBridge)
