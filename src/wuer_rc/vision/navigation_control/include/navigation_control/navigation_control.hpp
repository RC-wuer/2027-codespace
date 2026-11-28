#ifndef NAVIGATION_CONTROL_NAVIGATION_CONTROL_HPP
#define NAVIGATION_CONTROL_NAVIGATION_CONTROL_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <interfaces_vis/msg/vis_control.hpp>
#include <interfaces_vis/msg/pose2_d.hpp>
#include <interfaces_vis/srv/navigate_waypoint.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <future>
#include <atomic>

namespace navigation_control
{

class NavigationControl : public rclcpp::Node
{
public:
    explicit NavigationControl(const rclcpp::NodeOptions &options);

private:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose =
        rclcpp_action::ClientGoalHandle<NavigateToPose>;

    // ============================================================
    // Service — 一次一个目标点
    // ============================================================

    void navigate_callback(
        const interfaces_vis::srv::NavigateWaypoint::Request::SharedPtr request,
        interfaces_vis::srv::NavigateWaypoint::Response::SharedPtr response);

    // ============================================================
    // Mode 0 — TF 通路
    // ============================================================

    void start_tf_mode();
    void tf_timer_callback();
    bool check_tf_arrival();

    // ============================================================
    // Mode 1 — nav2 通路
    // ============================================================

    void start_nav2_mode();
    void nav2_feedback_callback(
        GoalHandleNavigateToPose::SharedPtr goal_handle,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback);
    void nav2_result_callback(
        const GoalHandleNavigateToPose::WrappedResult &result);

    // ============================================================
    // 矫正 (3-phase post-nav2 correction, + lite for action=0,
    //       + track_yaw for non-weapon precision actions)
    // ============================================================

    void start_correction();
    void start_correction_lite();
    void start_correction_track_yaw();
    void correction_thread();
    bool get_current_pose(double &x, double &y, double &yaw);
    bool rotate_to_heading(double target_x, double target_y, double pass_yaw);
    bool move_forward_to_point(double target_x, double target_y, double pass_dist);
    bool move_forward_with_yaw_track(double target_x, double target_y,
                                     double target_yaw, double pass_dist, double pass_yaw);
    bool rotate_to_absolute_yaw(double target_yaw, double pass_yaw);
    void handoff_to_visual_servo();
    bool wait_visual_convergence();

    // ============================================================
    // 内部
    // ============================================================

    void finish(bool success, const std::string &msg);
    bool is_precision_action(int action) const;
    void load_yaml_config();

    // ============================================================
    // 通信接口
    // ============================================================

    rclcpp::Service<interfaces_vis::srv::NavigateWaypoint>::SharedPtr navigate_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr skip_srv_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr tf_timer_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<interfaces_vis::msg::VisControl>::SharedPtr vis_control_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr correction_phase_pub_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr visual_servo_client_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr visual_converged_sub_;
    std::atomic<bool> visual_converged_{false};
    rclcpp::Subscription<interfaces_vis::msg::VisControl>::SharedPtr vis_control_sub_;
    int8_t cached_move_z_{0};
    int8_t cached_arm_action_{0};

    // Robot pose broadcast for GUI (field-frame + map-frame raw)
    rclcpp::Publisher<interfaces_vis::msg::Pose2D>::SharedPtr robot_pose_pub_;
    rclcpp::Publisher<interfaces_vis::msg::Pose2D>::SharedPtr robot_pose_map_pub_;
    rclcpp::TimerBase::SharedPtr robot_pose_timer_;

    // Callback groups: service blocks on its own thread; everything else
    // (timer, action client callbacks) runs on a reentrant group so it can
    // fire in parallel with the blocked service.
    rclcpp::CallbackGroup::SharedPtr service_cb_group_;
    rclcpp::CallbackGroup::SharedPtr internal_cb_group_;

    // ============================================================
    // 当前目标点状态
    // ============================================================

    double target_x_ = 0, target_y_ = 0, target_yaw_ = 0;
    int8_t mode_ = 0;
    int8_t action_ = 0;

    interfaces_vis::srv::NavigateWaypoint::Response::SharedPtr pending_response_;
    std::promise<bool> done_promise_;
    std::atomic<bool> finished_{false};
    std::atomic<bool> correction_active_{false};

    GoalHandleNavigateToPose::SharedPtr current_goal_handle_;

    // nav2 resend 节流: ABORTED 立即重发会被 nav2 5ms 一轮死循环挡掉
    rclcpp::Time last_resend_time_;
    static constexpr double kResendMinIntervalSec = 1.0;

    // ============================================================
    // 矫正参数
    // ============================================================

    double x_speed_ = 0.2;
    double yaw_speed_ = 0.4;
    double override_x_speed_ = 0.0;       // waypoint 级覆盖, 0=使用 YAML 默认
    double override_yaw_speed_ = 0.0;     // waypoint 级覆盖, 0=使用 YAML 默认
    double yaw_track_kp_ = 2.0;

    double eff_x_speed() const { return override_x_speed_ > 0.0 ? override_x_speed_ : x_speed_; }
    double eff_yaw_speed() const { return override_yaw_speed_ > 0.0 ? override_yaw_speed_ : yaw_speed_; }   // track_yaw: yaw_err (rad) → angular.z P 增益
    double kp_dist_ = 0.3;        // track_yaw: dist (m) → linear.x P 增益
    double arrive_dist_ = 0.15;
    double arrive_yaw_ = 5.0 * M_PI / 180.0;
    double trig_dist_ = 0.08;
    double trig_yaw_ = 3.0 * M_PI / 180.0;
    double pass_dist_ = 0.04;
    double pass_yaw_ = 1.0 * M_PI / 180.0;

    // G4: action=0 lite 矫正通过阈值
    double g4_dist_ = 0.25;
    double g4_yaw_ = 15.0 * M_PI / 180.0;

    // G5: action=9 切视觉伺服的退出阈值
    double g5_dist_ = 0.10;
    double g5_yaw_ = 5.0 * M_PI / 180.0;

    long waypoint_timeout_sec_ = 600;        // 单点 nav 超时,默认 10 分钟
    double phase_timeout_sec_ = 100.0;       // 单个矫正 phase 的 wall-clock 上限

    // 目标点局部偏移 (target 自身坐标系)
    double offset_x_ = 0.0;       // m
    double offset_y_ = 0.0;       // m
    double offset_yaw_ = 0.0;     // rad (yaml 里写 deg, load 时转)

    // TF: robot base frame name (e.g. "base_link")
    std::string robot_base_frame_ = "base_link";
};

}  // namespace navigation_control

#endif
