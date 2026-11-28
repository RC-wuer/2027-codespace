#ifndef TEST_BRIDGE_HPP
#define TEST_BRIDGE_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "interfaces_vis/msg/vis_control.hpp"
#include "interfaces_vis/msg/light.hpp"
#include "interfaces_vis/msg/to_stm32.hpp"
#include <random>
#include <chrono>

class TestBridgeInput : public rclcpp::Node
{
public:
    explicit TestBridgeInput(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    // 发布器
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_lidar_cmd_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_vision_cmd_;
    rclcpp::Publisher<interfaces_vis::msg::VisControl>::SharedPtr pub_vis_control_;
    rclcpp::Publisher<interfaces_vis::msg::Light>::SharedPtr pub_light_;

    // 订阅器（接收 MainBridge 输出）
    rclcpp::Subscription<interfaces_vis::msg::ToSTM32>::SharedPtr sub_to_stm32_;

    // 定时器
    rclcpp::TimerBase::SharedPtr timer_lidar_;
    rclcpp::TimerBase::SharedPtr timer_vision_cmd_;
    rclcpp::TimerBase::SharedPtr timer_vis_control_;
    rclcpp::TimerBase::SharedPtr timer_light_;

    // 随机数生成器
    std::random_device rd_;
    std::mt19937 gen_;
    std::uniform_real_distribution<> vel_dist_;      // 速度范围 [-1.0, 1.0]
    std::uniform_real_distribution<> ang_dist_;      // 角速度范围 [-2.0, 2.0]
    std::uniform_int_distribution<> int8_dist_;      // int8 范围 [0, 255]
    std::uniform_int_distribution<> bool_dist_;      // bool 范围 [0, 1]

    // 统计
    size_t rx_count_;
    double min_latency_ms_, max_latency_ms_, sum_latency_ms_;
    std::chrono::time_point<std::chrono::system_clock> last_rx_time_;

    void publish_lidar();
    void publish_vision_cmd();
    void publish_vis_control();
    void publish_light();
    void to_stm32_callback(const interfaces_vis::msg::ToSTM32::SharedPtr msg);
    void print_statistics();
};

#endif