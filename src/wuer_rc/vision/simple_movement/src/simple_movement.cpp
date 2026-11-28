// vision_control.hpp 或 vision_control.cpp 的完整内容
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <cmath>
#include <memory>
#include <vector>
#include <algorithm>
#include <iostream>
#include <rclcpp_components/register_node_macro.hpp>
#include "interfaces_vis/shared_constants.hpp"
namespace simple_movement
{
    /**
     * @brief 视觉伺服参数结构体，包含控制阈值、限幅、TF帧名以及PI控制器参数
     */
    struct VisionParameter
    {
    public:
        // 原有参数（简单控制用）
        float delta_linear_threshold = 0.01f;              ///< 线性差距大阈值（超过则最大速度）
        float delta_linear_deadzone = 0.001f;              ///< 线性差距死区（小于此值认为到达）
        float delta_angular_threshold = 0.01f;             ///< 角度差距大阈值（弧度）
        float delta_angular_deadzone = 0.001f;             ///< 角度差距死区（弧度）
        float vx_max_abs = 0.1f;                           ///< 最大X轴线速度 (m/s)
        float vy_max_abs = 0.1f;                           ///< 最大Y轴线速度 (m/s)
        float wz_max_abs = 0.1f;                           ///< 最大Z轴角速度 (rad/s)
        float wy_max_abs = 0.1f;                           ///< 最大Y轴角速度 (rad/s) – 未使用
        float vz_max_abs = 0.1f;                           ///< 最大Z轴线速度 (m/s) – 未使用
        std::string target_frame = "target_frame";         ///< 目标坐标系名
        std::string gripper_frame = "gripper_frame";       ///< 夹爪坐标系名
        std::string robot_base_frame = "base_link"; ///< 机器人底盘坐标系名

        // PI控制专用参数
        float gripper_offset_x = 0.3;   ///< 夹爪在机器人base_link系下的X偏移 (米)
        float gripper_offset_y = 0.0;   ///< 夹爪在机器人base_link系下的Y偏移 (米)
        float gripper_offset_yaw = 0.0; ///< 夹爪相对于base_link的偏航角偏移 (弧度)
        float desired_target_x = 0.0;   ///< 期望目标相对夹爪的X位置 (夹爪坐标系下)
        float desired_target_y = 0.0;   ///< 期望目标相对夹爪的Y位置 (夹爪坐标系下)
        float desired_target_yaw = 0.0; ///< 期望目标相对夹爪的偏航角 (弧度)
        float Kp_linear = 1.0;          ///< 线速度比例增益
        float Ki_linear = 0.2;          ///< 线速度积分增益
        float Kp_angular = 1.5;         ///< 角速度比例增益
        float Ki_angular = 0.3;         ///< 角速度积分增益
        float anti_windup_limit = 0.5;  ///< 积分项限幅绝对值
        double dt = 0.02;               ///< 控制周期 (秒)，由定时器频率决定

        // 原有平方根系数（简单控制用）
        float k_vx_sqrt = vx_max_abs / std::sqrt(delta_linear_threshold);
        float k_vy_sqrt = vy_max_abs / std::sqrt(delta_linear_threshold);
        float k_vz_sqrt = vz_max_abs / std::sqrt(delta_linear_threshold);
        float k_wy_sqrt = wy_max_abs / std::sqrt(delta_angular_threshold);
        float k_wz_sqrt = wz_max_abs / std::sqrt(delta_angular_threshold);

        /**
         * @brief 刷新平方根系数（当阈值或最大速度改变时调用）
         */
        void k_sqrt_refresh()
        {
            k_vx_sqrt = vx_max_abs / std::sqrt(delta_linear_threshold);
            k_vy_sqrt = vy_max_abs / std::sqrt(delta_linear_threshold);
            k_vz_sqrt = vz_max_abs / std::sqrt(delta_linear_threshold);
            k_wy_sqrt = wy_max_abs / std::sqrt(delta_angular_threshold);
            k_wz_sqrt = wz_max_abs / std::sqrt(delta_angular_threshold);
            std::cout << "K_Sqrt更新" << std::endl;
        }
    };

    /**
     * @brief 视觉伺服运动控制器，提供简单非线性控制与PI控制两种实现
     */
    class VisionMovement
    {
    public:
        /**
         * @brief 构造函数，初始化积分项为零
         */
        VisionMovement()
            : integral_linear_x_(0.0), integral_linear_y_(0.0), integral_angular_(0.0)
        {
        }

        /**
         * @brief 简单非线性控制器（平方根+分段式）
         * @param delta_x 目标相对于夹爪的X方向差距 (夹爪坐标系下, 米)
         * @param delta_y 目标相对于夹爪的Y方向差距 (夹爪坐标系下, 米)
         * @param delta_theta_z 目标相对于夹爪的偏航角差距 (夹爪坐标系下, 弧度)
         * @param stopped [out] 是否所有差距均小于死区
         * @param v_X [out] 机器人X线速度 (m/s)
         * @param v_Y [out] 机器人Y线速度 (m/s)
         * @param omiga_Z [out] 机器人Z角速度 (rad/s)
         * @param parameter 控制参数 (包含阈值、最大速度等)
         */
        void simple_control(const float delta_x, const float delta_y, const float delta_theta_z,
                            bool &stopped, float &v_X, float &v_Y, float &omiga_Z,
                            VisionParameter &parameter)
        {
            vx_controler(delta_x, x_stopped_, v_X, parameter);
            vy_controler(delta_y, y_stopped_, v_Y, parameter);
            wz_controler(delta_theta_z, wz_stopped_, omiga_Z, parameter);
            stopped = (x_stopped_ && y_stopped_ && wz_stopped_);
        }

        /**
         * @brief PI控制器 + 运动学转换，输出机器人坐标系下的速度指令
         * @param delta_x 目标相对于夹爪的X方向差距 (夹爪坐标系下, 米)
         * @param delta_y 目标相对于夹爪的Y方向差距 (夹爪坐标系下, 米)
         * @param delta_theta_z 目标相对于夹爪的偏航角差距 (夹爪坐标系下, 弧度)
         * @param param 控制参数 (包含PI增益、运动学参数、限幅等)
         * @param vx_robot [out] 机器人X线速度 (m/s, base_link系下)
         * @param vy_robot [out] 机器人Y线速度 (m/s, base_link系下)
         * @param wz_robot [out] 机器人Z角速度 (rad/s, base_link系下)
         * @note 必须保证 param.dt 设置正确，积分项在类内部持续累加
         */
        void pi_control(const float delta_x, const float delta_y, const float delta_theta_z,
                        VisionParameter &param,
                        float &vx_robot, float &vy_robot, float &wz_robot)
        {
            // 1. 死区处理（防止噪声抖动）
            float err_x = (std::fabs(delta_x) < param.delta_linear_deadzone) ? 0.0f : delta_x;
            float err_y = (std::fabs(delta_y) < param.delta_linear_deadzone) ? 0.0f : delta_y;
            float err_yaw = (std::fabs(delta_theta_z) < param.delta_angular_deadzone) ? 0.0f : delta_theta_z;

            // 2. PI控制器：期望夹爪速度（夹爪坐标系下）
            float vx_gripper_cmd = param.Kp_linear * err_x + param.Ki_linear * integral_linear_x_;
            float vy_gripper_cmd = param.Kp_linear * err_y + param.Ki_linear * integral_linear_y_;
            float wz_gripper_cmd = param.Kp_angular * err_yaw + param.Ki_angular * integral_angular_;

            // 3. 更新积分项（离散积分 + 抗饱和限幅）
            integral_linear_x_ += err_x * param.dt;
            integral_linear_y_ += err_y * param.dt;
            integral_angular_ += err_yaw * param.dt;

            integral_linear_x_ = std::clamp((float)integral_linear_x_, -param.anti_windup_limit, param.anti_windup_limit);
            integral_linear_y_ = std::clamp((float)integral_linear_y_, -param.anti_windup_limit, param.anti_windup_limit);
            integral_angular_ = std::clamp((float)integral_angular_, -param.anti_windup_limit, param.anti_windup_limit);

            // 4. 运动学转换：已知固定变换 base_link -> gripper (平移 r, 旋转 R)
            tf2::Transform base_to_gripper;
            base_to_gripper.setOrigin(tf2::Vector3(param.gripper_offset_x, param.gripper_offset_y, 0.0));
            tf2::Quaternion q;
            q.setRPY(0, 0, param.gripper_offset_yaw);
            base_to_gripper.setRotation(q);

            tf2::Vector3 r = base_to_gripper.getOrigin();
            tf2::Matrix3x3 R_base_to_gripper(base_to_gripper.getRotation());

            // 角速度：夹爪角速度 = 机器人角速度，转换到 base_link 系表达
            tf2::Vector3 wz_gripper_in_gripper(0.0, 0.0, wz_gripper_cmd);
            tf2::Vector3 wz_base_in_base = R_base_to_gripper * wz_gripper_in_gripper;
            float wz_cmd = static_cast<float>(wz_base_in_base.z());

            // 变化率限制: 防止首次命中 TF 时 wz 瞬间跳变
            float max_wz_step = param.wz_max_abs * static_cast<float>(param.dt) * 5.0f;
            wz_cmd = std::clamp(wz_cmd, prev_wz_cmd_ - max_wz_step, prev_wz_cmd_ + max_wz_step);
            prev_wz_cmd_ = wz_cmd;

            // 线速度：将夹爪期望线速度从 gripper 系转到 base_link 系
            tf2::Vector3 v_gripper_in_gripper(vx_gripper_cmd, vy_gripper_cmd, 0.0);
            tf2::Vector3 v_gripper_in_base = R_base_to_gripper * v_gripper_in_gripper;

            // 刚体运动学：v_gripper = v_base + w × r  => v_base = v_gripper - w × r
            tf2::Vector3 w_cross_r = tf2::Vector3(0, 0, wz_cmd).cross(r);
            tf2::Vector3 v_base_in_base = v_gripper_in_base - w_cross_r;

            // 5. 限幅
            float linear_speed = std::hypot(static_cast<double>(v_base_in_base.x()),
                                            static_cast<double>(v_base_in_base.y()));
            if (linear_speed > param.vx_max_abs)
            {
                float scale = param.vx_max_abs / linear_speed;
                vx_robot = v_base_in_base.x() * scale;
                vy_robot = v_base_in_base.y() * scale;
            }
            else
            {
                vx_robot = static_cast<float>(v_base_in_base.x());
                vy_robot = static_cast<float>(v_base_in_base.y());
            }
            wz_robot = std::clamp(wz_cmd, -param.wz_max_abs, param.wz_max_abs);

            // 6. 最终输出死区（避免微小指令）
            if (std::fabs(vx_robot) < param.delta_linear_deadzone)
                vx_robot = 0.0f;
            if (std::fabs(vy_robot) < param.delta_linear_deadzone)
                vy_robot = 0.0f;
            if (std::fabs(wz_robot) < param.delta_angular_deadzone)
                wz_robot = 0.0f;
        }

        /**
         * @brief 重置所有积分项（当切换控制器或目标改变时调用）
         */
        void reset_integral()
        {
            integral_linear_x_ = 0.0;
            integral_linear_y_ = 0.0;
            integral_angular_ = 0.0;
            prev_wz_cmd_ = 0.0f;
        }

    private:
        // 原有简单控制器内部函数（保持不变）
        void vx_controler(const float delta_x, bool &stopped, float &v_X, VisionParameter &parameter)
        {
            float abs_dx = std::abs(delta_x);
            int sign = (delta_x > 0) ? 1 : -1;
            if (abs_dx > parameter.delta_linear_threshold)
            {
                v_X = sign * parameter.vx_max_abs;
                stopped = false;
            }
            else if (abs_dx < parameter.delta_linear_deadzone)
            {
                v_X = 0.0f;
                stopped = true;
            }
            else
            {
                v_X = parameter.k_vx_sqrt * std::sqrt(abs_dx);
                if (v_X > parameter.vx_max_abs)
                    v_X = sign * parameter.vx_max_abs;
                else
                    v_X = sign * v_X;
                stopped = false;
            }
        }

        void vy_controler(const float delta_y, bool &stopped, float &v_Y, VisionParameter &parameter)
        {
            float abs_dy = std::abs(delta_y);
            int sign = (delta_y > 0) ? 1 : -1;
            if (abs_dy > parameter.delta_linear_threshold)
            {
                v_Y = sign * parameter.vy_max_abs;
                stopped = false;
            }
            else if (abs_dy < parameter.delta_linear_deadzone)
            {
                v_Y = 0.0f;
                stopped = true;
            }
            else
            {
                v_Y = parameter.k_vy_sqrt * std::sqrt(abs_dy);
                if (v_Y > parameter.vy_max_abs)
                    v_Y = sign * parameter.vy_max_abs;
                else
                    v_Y = sign * v_Y;
                stopped = false;
            }
        }

        void wz_controler(const float delta_z, bool &stopped, float &omiga_Z, VisionParameter &parameter)
        {
            float abs_d_theta_z = std::abs(delta_z);
            int sign = (delta_z > 0) ? 1 : -1;
            if (abs_d_theta_z > parameter.delta_angular_threshold)
            {
                omiga_Z = sign * parameter.wz_max_abs;
                stopped = false;
            }
            else if (abs_d_theta_z < parameter.delta_angular_deadzone)
            {
                omiga_Z = 0.0f;
                stopped = true;
            }
            else
            {
                omiga_Z = parameter.k_wz_sqrt * std::sqrt(abs_d_theta_z);
                if (omiga_Z > parameter.wz_max_abs)
                    omiga_Z = sign * parameter.wz_max_abs;
                else
                    omiga_Z = sign * omiga_Z;
                stopped = false;
            }
        }

        // 积分状态变量（用于 PI 控制器）
        double integral_linear_x_;
        double integral_linear_y_;
        double integral_angular_;

        // 简单控制器状态标志（原有逻辑）
        bool x_stopped_ = true;
        bool y_stopped_ = true;
        bool wz_stopped_ = true;

        float prev_wz_cmd_ = 0.0f;   // wz 变化率限制用 (PI 控制首次命中不跳变)
    };

    /**
     * @brief ROS2节点，负责TF监听、位姿差距计算，并调用VisionMovement进行速度计算
     */
    class SimpleMovement : public rclcpp::Node
    {
    public:
        SimpleMovement(const rclcpp::NodeOptions &options) : Node("simple_movement",options)
        {
            // 参数声明（原有 + 新增）
            this->declare_parameter<float>("delta_linear_threshold", parameter.delta_linear_threshold);
            this->declare_parameter<float>("delta_linear_deadzone", parameter.delta_linear_deadzone);
            this->declare_parameter<float>("delta_angular_threshold", parameter.delta_angular_threshold);
            this->declare_parameter<float>("delta_angular_deadzone", parameter.delta_angular_deadzone);
            this->declare_parameter<float>("vx_max_abs", parameter.vx_max_abs);
            this->declare_parameter<float>("vy_max_abs", parameter.vy_max_abs);
            this->declare_parameter<float>("wz_max_abs", parameter.wz_max_abs);
            this->declare_parameter<float>("wy_max_abs", parameter.wy_max_abs);
            this->declare_parameter<float>("vz_max_abs", parameter.vz_max_abs);
            this->declare_parameter<std::string>("target_frame", parameter.target_frame);
            this->declare_parameter<std::string>("gripper_frame", parameter.gripper_frame);
            this->declare_parameter<std::string>("robot_base_frame", parameter.robot_base_frame);
            // PI相关参数
            this->declare_parameter<float>("gripper_offset_x", parameter.gripper_offset_x);
            this->declare_parameter<float>("gripper_offset_y", parameter.gripper_offset_y);
            this->declare_parameter<float>("gripper_offset_yaw", parameter.gripper_offset_yaw);
            this->declare_parameter<float>("desired_target_x", parameter.desired_target_x);
            this->declare_parameter<float>("desired_target_y", parameter.desired_target_y);
            this->declare_parameter<float>("desired_target_yaw", parameter.desired_target_yaw);
            this->declare_parameter<float>("Kp_linear", parameter.Kp_linear);
            this->declare_parameter<float>("Ki_linear", parameter.Ki_linear);
            this->declare_parameter<float>("Kp_angular", parameter.Kp_angular);
            this->declare_parameter<float>("Ki_angular", parameter.Ki_angular);
            this->declare_parameter<float>("anti_windup_limit", parameter.anti_windup_limit);
            this->declare_parameter<double>("control_rate_hz", 50.0);
            this->declare_parameter<bool>("use_pi_control", true); // 默认使用PI控制器

            // 读取速率并设置dt
            double rate_hz = this->get_parameter("control_rate_hz").as_double();
            parameter.dt = 1.0 / rate_hz;

            // 构建期望变换（用于位姿差距计算）
            tf2::Transform desired;
            desired.setOrigin(tf2::Vector3(parameter.desired_target_x, parameter.desired_target_y, 0.0));
            tf2::Quaternion q_des;
            q_des.setRPY(0, 0, parameter.desired_target_yaw);
            desired.setRotation(q_des);
            desired_target_in_gripper_ = tf2::toMsg(desired);

            // 初始化TF监听器
            tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf2_transform_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

            // 创建速度发布者（根据底盘需要可能是Twist或TwistStamped，这里使用Twist）
            pub_to_robot_ = this->create_publisher<geometry_msgs::msg::Twist>(
                interfaces_vis::constants::topic::SIMPLE_CMD_VEL, 10);

            // 定时器
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(static_cast<int>(1000.0 / rate_hz)),
                std::bind(&SimpleMovement::control_loop, this));

            RCLCPP_INFO(this->get_logger(), "SimpleMovement 启动，控制频率 %.1f Hz, 使用%s控制器",
                        rate_hz, this->get_parameter("use_pi_control").as_bool() ? "PI" : "简单");

            // simple_movement 只负责发 /simple_cmd_vel,不再发 VisControl
            // (channel 选择由 mapper_vision 决定,见 trigger_action / start_nav_callback)
        }

    private:
        std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf2_transform_listener_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_to_robot_;
        rclcpp::TimerBase::SharedPtr timer_;

        VisionParameter parameter;
        VisionMovement movement_;
        geometry_msgs::msg::Transform desired_target_in_gripper_;

        void control_loop()
        {
            // 1. 获取当前目标相对于夹爪的变换
            geometry_msgs::msg::TransformStamped target_to_gripper_msg;
            try
            {
                // lookupTransform(target, source) 返回source在target下的位姿
                // 获取 gripper 在 target 下的位姿，再求逆得到 target 在 gripper 下的位姿
                target_to_gripper_msg = tf2_buffer_->lookupTransform(parameter.gripper_frame,
                                                                     parameter.target_frame,
                                                                     tf2::TimePointZero);
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "TF查询失败: %s", ex.what());
                return;
            }

            // 2. 计算目标相对于夹爪的位姿差距（在夹爪坐标系下）
            tf2::Transform T_current, T_desired, T_error;
            tf2::fromMsg(target_to_gripper_msg.transform, T_current);
            tf2::fromMsg(desired_target_in_gripper_, T_desired);
            T_error = T_current.inverse() * T_desired; // 目标在gripper坐标系下的位姿

            tf2::Vector3 pos_err_vec = T_error.getOrigin();
            double err_x = pos_err_vec.x();
            double err_y = pos_err_vec.y();
            double yaw_err = tf2::getYaw(T_error.getRotation());
            // 角度归一化
            yaw_err = std::fmod(yaw_err + M_PI, 2.0 * M_PI);
            if (yaw_err < 0.0)
                yaw_err += 2.0 * M_PI;
            yaw_err -= M_PI;

            // 3. 根据参数选择控制器
            bool use_pi = this->get_parameter("use_pi_control").as_bool();
            geometry_msgs::msg::Twist cmd_vel;

            if (use_pi)
            {
                float vx, vy, wz;
                movement_.pi_control(static_cast<float>(err_x),
                                     static_cast<float>(err_y),
                                     static_cast<float>(yaw_err),
                                     parameter,
                                     vx, vy, wz);
                cmd_vel.linear.x = vx;
                cmd_vel.linear.y = vy;
                cmd_vel.angular.z = wz;
            }
            else
            {
                bool stopped;
                float vx, vy, wz;
                movement_.simple_control(static_cast<float>(err_x),
                                         static_cast<float>(err_y),
                                         static_cast<float>(yaw_err),
                                         stopped, vx, vy, wz,
                                         parameter);
                cmd_vel.linear.x = vx;
                cmd_vel.linear.y = vy;
                cmd_vel.angular.z = wz;
                // 可选择在停顿时额外处理
            }

            // 4. 发布速度指令
            pub_to_robot_->publish(cmd_vel);
        }
    };
};
RCLCPP_COMPONENTS_REGISTER_NODE(simple_movement::SimpleMovement)