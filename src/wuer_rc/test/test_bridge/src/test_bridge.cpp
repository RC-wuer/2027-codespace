#include "test_bridge/test_bridge.hpp"
#include "interfaces_vis/shared_constants.hpp"
#include <chrono>
#include <cmath>

TestBridgeInput::TestBridgeInput(const rclcpp::NodeOptions &options)
    : Node("test_bridge_input", options),
      gen_(rd_()),
      vel_dist_(-1.0, 1.0),
      ang_dist_(-2.0, 2.0),
      int8_dist_(0, 255),
      bool_dist_(0, 1),
      rx_count_(0),
      min_latency_ms_(1e9),
      max_latency_ms_(0.0),
      sum_latency_ms_(0.0),
      last_rx_time_(std::chrono::system_clock::now())
      
{
    namespace topic = interfaces_vis::constants::topic;
    // 创建发布器
    pub_lidar_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>(topic::NAV_CMD_VEL, 10);
    pub_vision_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>(topic::SIMPLE_CMD_VEL, 10);
    pub_vis_control_ = this->create_publisher<interfaces_vis::msg::VisControl>(topic::VIS_CONTROL, 10);
    pub_light_ = this->create_publisher<interfaces_vis::msg::Light>(topic::LIGHT, 10);

    // 订阅 MainBridge 的输出
    sub_to_stm32_ = this->create_subscription<interfaces_vis::msg::ToSTM32>(
        topic::BRIDGE_STM32, 100, std::bind(&TestBridgeInput::to_stm32_callback, this, std::placeholders::_1));

        

    // 创建定时器（频率：Hz）
    timer_lidar_ = this->create_wall_timer(std::chrono::milliseconds(1000/30),   // 33.33 ms
        std::bind(&TestBridgeInput::publish_lidar, this));
    timer_vision_cmd_ = this->create_wall_timer(std::chrono::milliseconds(1000/200), // 5 ms
        std::bind(&TestBridgeInput::publish_vision_cmd, this));
    timer_vis_control_ = this->create_wall_timer(std::chrono::milliseconds(1000/200), // 5 ms
        std::bind(&TestBridgeInput::publish_vis_control, this));
    timer_light_ = this->create_wall_timer(std::chrono::milliseconds(1000/20),    // 50 ms
        std::bind(&TestBridgeInput::publish_light, this));

    RCLCPP_INFO(this->get_logger(), "TestBridgeInput started: Lidar=30Hz, VisionCmd=200Hz, VisControl=200Hz, Light=20Hz");
}

void TestBridgeInput::publish_lidar()
{
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = vel_dist_(gen_);
    msg.linear.y = vel_dist_(gen_);
    msg.linear.z = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = ang_dist_(gen_);
    pub_lidar_cmd_->publish(msg);
}

void TestBridgeInput::publish_vision_cmd()
{
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = vel_dist_(gen_);
    msg.linear.y = vel_dist_(gen_);
    msg.linear.z = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = ang_dist_(gen_);
    pub_vision_cmd_->publish(msg);
}

void TestBridgeInput::publish_vis_control()
{
    auto msg = interfaces_vis::msg::VisControl();
    msg.cmd_vel_channel = int8_dist_(gen_) % 3;  // 随机通道: NAV2, SIMPLE, STOP
    msg.arm_action = int8_dist_(gen_) % 6;       // 0-5
    msg.move_z     = int8_dist_(gen_) % 3;       // 0-2
    msg.connect_r1 = bool_dist_(gen_) == 1;
    msg.climb_r1   = bool_dist_(gen_) == 1;
    pub_vis_control_->publish(msg);
}

void TestBridgeInput::publish_light()
{
    auto msg = interfaces_vis::msg::Light();
    msg.light_color = int8_dist_(gen_);
    pub_light_->publish(msg);
}

void TestBridgeInput::to_stm32_callback(const interfaces_vis::msg::ToSTM32::SharedPtr msg)
{
    auto now = std::chrono::system_clock::now();
    double now_time = std::chrono::duration<double>(now.time_since_epoch()).count();
    double latency_ms = (now_time - msg->time) * 1000.0;  // msg->time 是 float32 秒
    rx_count_++;
    sum_latency_ms_ += latency_ms;
    if (latency_ms < min_latency_ms_) min_latency_ms_ = latency_ms;
    if (latency_ms > max_latency_ms_) max_latency_ms_ = latency_ms;

    // 每 1000 条消息打印一次统计
    if (rx_count_ % 1000 == 0) {
        print_statistics();
    }

    // 可选：检查接收间隔（评估 MainBridge 发送频率是否稳定）
    if (last_rx_time_ != std::chrono::time_point<std::chrono::system_clock>{}) {
        double interval_ms = std::chrono::duration<double>(now - last_rx_time_).count() * 1000.0;
        if (interval_ms > 25) { // 假设期望 50Hz 以上，间隔大于 25ms 警告
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "Large interval: %.2f ms", interval_ms);
        }
    }
    last_rx_time_ = now;
}

void TestBridgeInput::print_statistics()
{
    double avg_latency = sum_latency_ms_ / rx_count_;
    RCLCPP_INFO(this->get_logger(),
                "Statistics after %zu messages: min=%.3f ms, max=%.3f ms, avg=%.3f ms",
                rx_count_, min_latency_ms_, max_latency_ms_, avg_latency);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TestBridgeInput>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}