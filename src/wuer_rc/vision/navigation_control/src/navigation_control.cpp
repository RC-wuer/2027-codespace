#include "wuer_config/paths.hpp"
#include "navigation_control/navigation_control.hpp"

#include <cmath>
#include <thread>
#include <chrono>
#include <cstdlib>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <yaml-cpp/yaml.h>
#include <std_srvs/srv/trigger.hpp>
#include "interfaces_vis/shared_constants.hpp"

namespace navigation_control
{

namespace topic = interfaces_vis::constants::topic;
namespace service = interfaces_vis::constants::service;
using interfaces_vis::constants::CmdVelChannel;

NavigationControl::NavigationControl(const rclcpp::NodeOptions &options)
    : Node("navigation_control", options)
{
    // Two callback groups: service is mutex (its own thread); internal
    // (timer / action callbacks) is reentrant so it can fire while the
    // service-callback thread is blocked waiting for finish().
    service_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    internal_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant);

    navigate_srv_ = this->create_service<interfaces_vis::srv::NavigateWaypoint>(
        service::NAVIGATE_WAYPOINT,
        std::bind(&NavigationControl::navigate_callback, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cb_group_);

    skip_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/navigation/skip",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
            finish(true, "skipped");
            res->success = true;
            res->message = "waypoint skipped";
        },
        rmw_qos_profile_services_default,
        internal_cb_group_);  // skip 用 internal 组，否则被 navigate_callback 阻塞

    // Mode 0: TF
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // Mode 1: nav2 action client — pinned to the internal group so its
    // callbacks (feedback/result) can fire on a different thread than the
    // service-callback thread.
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(
        this, "/navigate_to_pose", internal_cb_group_);

    // Correction: publish to /simple_cmd_vel (bridge SIMPLE channel)
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        topic::SIMPLE_CMD_VEL, 10);

    vis_control_pub_ = this->create_publisher<interfaces_vis::msg::VisControl>(
        topic::VIS_CONTROL, 10);

    correction_phase_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/navigation/correction_phase", 10);

    visual_servo_client_ = this->create_client<std_srvs::srv::SetBool>(
        "/visual_servo/enable");

    visual_converged_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/visual_servo/converged", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            visual_converged_ = msg->data;
        });

    // 缓存 mapper_vision 发的 move_z/arm_action, 矫正时不下发 0 覆盖
    vis_control_sub_ = this->create_subscription<interfaces_vis::msg::VisControl>(
        topic::VIS_CONTROL, 10,
        [this](const interfaces_vis::msg::VisControl::SharedPtr msg) {
            cached_move_z_ = msg->move_z;
            cached_arm_action_ = msg->arm_action;
        });

    // Publish robot pose at 20 Hz for GUI visualization
    robot_pose_pub_ = this->create_publisher<interfaces_vis::msg::Pose2D>(
        "/navigation/robot_pose", 10);
    robot_pose_map_pub_ = this->create_publisher<interfaces_vis::msg::Pose2D>(
        "/navigation/robot_pose_map", 10);
    robot_pose_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        [this]() {
            double x, y, yaw;
            if (!get_current_pose(x, y, yaw)) return;
            // 1) 发 map 系原始值 (用于标定计算)
            {
                interfaces_vis::msg::Pose2D map_msg;
                map_msg.x = x; map_msg.y = y; map_msg.yaw = yaw;
                robot_pose_map_pub_->publish(map_msg);
            }
            // 2) TF map→field: 发 field 系 (GUI 统一显示)
            auto now = this->now();
            // 先刷新 TF (用同一时间戳)，防止过期
            if (offset_x_ != 0.0 || offset_y_ != 0.0 || offset_yaw_ != 0.0) {
                geometry_msgs::msg::TransformStamped tf;
                tf.header.stamp = now;
                tf.header.frame_id = "map";
                tf.child_frame_id = "field";
                tf.transform.translation.x = -offset_x_;
                tf.transform.translation.y = -offset_y_;
                tf.transform.translation.z = 0.0;
                double h = offset_yaw_ * 0.5;
                tf.transform.rotation.z = std::sin(h);
                tf.transform.rotation.w = std::cos(h);
                tf_broadcaster_->sendTransform(tf);
                tf_buffer_->setTransform(tf, "nav_ctrl");  // 直注 buffer，不等 /tf 回调
            }
            geometry_msgs::msg::PoseStamped in_map;
            in_map.header.frame_id = "map";
            in_map.header.stamp = now;
            in_map.pose.position.x = x;
            in_map.pose.position.y = y;
            in_map.pose.position.z = 0.0;
            double hy = yaw * 0.5;
            in_map.pose.orientation.z = std::sin(hy);
            in_map.pose.orientation.w = std::cos(hy);
            try {
                auto in_field = tf_buffer_->transform(in_map, "field",
                    std::chrono::milliseconds(100));
                interfaces_vis::msg::Pose2D msg;
                msg.x = in_field.pose.position.x;
                msg.y = in_field.pose.position.y;
                tf2::Quaternion q;
                tf2::fromMsg(in_field.pose.orientation, q);
                double roll, pitch;
                tf2::Matrix3x3(q).getRPY(roll, pitch, msg.yaw);
                robot_pose_pub_->publish(msg);
            } catch (const tf2::TransformException &e) {
                // TF 没就绪时发 map 系原始值
                interfaces_vis::msg::Pose2D msg;
                msg.x = x; msg.y = y; msg.yaw = yaw;
                robot_pose_pub_->publish(msg);
            }
        },
        internal_cb_group_);

    this->declare_parameter<std::string>("robot_base_frame", "base_link");
    this->declare_parameter<std::string>("yaml_config_path", "");
    robot_base_frame_ = this->get_parameter("robot_base_frame").as_string();

    load_yaml_config();

    RCLCPP_INFO(this->get_logger(), "navigation_control ready");
}

// ============================================================
// Service — 一次一个目标点
// ============================================================

void NavigationControl::navigate_callback(
    const interfaces_vis::srv::NavigateWaypoint::Request::SharedPtr request,
    interfaces_vis::srv::NavigateWaypoint::Response::SharedPtr response)
{
    target_x_ = request->target_x;
    target_y_ = request->target_y;
    target_yaw_ = request->target_yaw;
    mode_ = request->mode;
    action_ = request->action;
    override_x_speed_ = request->override_x_speed;
    override_yaw_speed_ = request->override_yaw_speed;

    RCLCPP_INFO(this->get_logger(),
        "Navigate waypoint (raw field): x=%.3f y=%.3f yaw=%.2f mode=%d action=%d area=%d"
        " x_speed=%.2f yaw_speed=%.2f",
        target_x_, target_y_, target_yaw_, mode_, action_, request->area,
        eff_x_speed(), eff_yaw_speed());

    // 通过静态 TF map→field 把 waypoint 从 field 系转到 map 系
    if (offset_x_ != 0.0 || offset_y_ != 0.0 || offset_yaw_ != 0.0) {
        // 刷新 TF，防止过期
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = this->now();
        tf.header.frame_id = "map";
        tf.child_frame_id = "field";
        tf.transform.translation.x = -offset_x_;
        tf.transform.translation.y = -offset_y_;
        tf.transform.translation.z = 0.0;
        double half = offset_yaw_ * 0.5;
        tf.transform.rotation.z = std::sin(half);
        tf.transform.rotation.w = std::cos(half);
        tf_broadcaster_->sendTransform(tf);
        tf_buffer_->setTransform(tf, "nav_ctrl");

        geometry_msgs::msg::PoseStamped in_field;
        in_field.header.frame_id = "field";
        in_field.header.stamp = this->now();
        in_field.pose.position.x = target_x_;
        in_field.pose.position.y = target_y_;
        in_field.pose.position.z = 0.0;
        double hy = target_yaw_ * 0.5;
        in_field.pose.orientation.z = std::sin(hy);
        in_field.pose.orientation.w = std::cos(hy);

        try {
            auto in_map = tf_buffer_->transform(in_field, "map", std::chrono::milliseconds(200));
            target_x_ = in_map.pose.position.x;
            target_y_ = in_map.pose.position.y;
            tf2::Quaternion q;
            tf2::fromMsg(in_map.pose.orientation, q);
            double roll, pitch;
            tf2::Matrix3x3(q).getRPY(roll, pitch, target_yaw_);
            RCLCPP_INFO(this->get_logger(),
                "TF field→map: (%.3f,%.3f)→(%.3f,%.3f) yaw=%.2f",
                request->target_x, request->target_y,
                target_x_, target_y_, target_yaw_);
        } catch (const tf2::TransformException &e) {
            RCLCPP_WARN(this->get_logger(),
                "TF field→map failed: %s — using field coords as-is", e.what());
        }
    }

    // Reset
    finished_ = false;
    done_promise_ = std::promise<bool>();
    std::shared_future<bool> done_future = done_promise_.get_future();
    pending_response_ = response;
    correction_active_ = false;
    current_goal_handle_.reset();
    last_resend_time_ = rclcpp::Time(0, 0, this->now().get_clock_type());

    if (mode_ == 0 || mode_ == 2) {
        start_tf_mode();
    } else {
        start_nav2_mode();
    }

    // Block waiting for finish() — internal_cb_group_ runs result/timer
    // callbacks on another thread of the MultiThreadedExecutor, which is
    // what flips finished_ to true. mode=1 时还兼做 pose 主动监视:
    // 一旦进 G1(中间点 action=0) 或 G2(精度点) 就立刻 cancel nav2 接管。
    // action==0: G1 触发, 其余: G2 触发
    const double poll_d_thresh = (action_ == 0) ? arrive_dist_ : trig_dist_;
    const double poll_y_thresh = (action_ == 0) ? arrive_yaw_  : trig_yaw_;

    auto start = std::chrono::steady_clock::now();
    auto timeout = std::chrono::seconds(waypoint_timeout_sec_);
    while (rclcpp::ok() && !finished_) {
        if (std::chrono::steady_clock::now() - start > timeout) {
            RCLCPP_WARN(this->get_logger(),
                "Waypoint timeout (%lds)", waypoint_timeout_sec_);
            finish(false, "timeout");
            break;
        }

        // 主动 pose 监视: mode=1, 矫正未启动时
        if (mode_ == 1 && !correction_active_) {
            double cx, cy, cyaw;
            if (get_current_pose(cx, cy, cyaw)) {
                double dist = std::hypot(target_x_ - cx, target_y_ - cy);
                double dyaw = std::atan2(std::sin(target_yaw_ - cyaw),
                                         std::cos(target_yaw_ - cyaw));
                if (dist < poll_d_thresh && std::abs(dyaw) < poll_y_thresh) {
                    const char *label = (action_ == 0) ? "G1" : "G2";
                    RCLCPP_INFO(this->get_logger(),
                        "Pose in %s (d=%.3f dyaw=%.1fdeg), cancel nav2",
                        label, dist, dyaw * 180.0 / M_PI);

                    if (current_goal_handle_) {
                        nav_client_->async_cancel_goal(current_goal_handle_);
                    }
                    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());

                    if (action_ == 0) {
                        // action=0: G1 触发 → 走 lite 矫正 (G4 收尾)
                        if (dist < g4_dist_ && std::abs(dyaw) < g4_yaw_) {
                            RCLCPP_INFO(this->get_logger(), "Already in G4, skip");
                            finish(true, "in G4");
                        } else {
                            start_correction_lite();
                        }
                    } else {
                        // action!=0: 走 track_yaw (先转 yaw → 平移+锁 yaw)
                        // action=9: 始终走矫正,不能 G3 跳过 (需要 visual_servo 接管)
                        if (dist < pass_dist_ && std::abs(dyaw) < pass_yaw_ && action_ != 9) {
                            RCLCPP_INFO(this->get_logger(), "Already in G3, skip correction");
                            finish(true, "in G3");
                        } else {
                            start_correction_track_yaw();
                        }
                    }
                    continue;
                }
            }
        }

        // 15ms poll: 0.4m/s 时每周期 6mm, 必定在 G2(0.25) 截获, 不让 nav2 先 reached
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    bool ok = done_future.get();
    pending_response_->success = ok;
    if (!ok && pending_response_->message.empty()) {
        pending_response_->message = "navigation failed";
    }
    pending_response_ = nullptr;

    RCLCPP_INFO(this->get_logger(), "Waypoint %s", ok ? "DONE" : "FAILED");
}

void NavigationControl::finish(bool success, const std::string &msg)
{
    if (finished_) return;
    finished_ = true;

    if (tf_timer_) {
        tf_timer_->cancel();
        tf_timer_.reset();
    }

    // 冲刷: 通知 bridge 走 stop 档,清掉 lidar_msg_/vision_msg_ 残留,STM32 减速归零
    // mapper 下个 waypoint 触发 nav 时会重新设 channel=0/1
    {
        auto vc = interfaces_vis::msg::VisControl();
        vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::STOP);
        vc.move_z = cached_move_z_;
        vc.arm_action = cached_arm_action_;
        vis_control_pub_->publish(vc);
    }

    done_promise_.set_value(success);
    if (pending_response_) {
        pending_response_->message = msg;
    }
}

// ============================================================
// Mode 0 — TF 通路
// ============================================================

void NavigationControl::start_tf_mode()
{
    RCLCPP_INFO(this->get_logger(), "Starting TF navigation to (%.3f, %.3f)",
                target_x_, target_y_);

    tf_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&NavigationControl::tf_timer_callback, this),
        internal_cb_group_);

    tf_timer_callback();
}

void NavigationControl::tf_timer_callback()
{
    // Publish map→target_frame TF
    {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = this->now();
        tf.header.frame_id = "map";
        tf.child_frame_id = "target_frame";
        tf.transform.translation.x = target_x_;
        tf.transform.translation.y = target_y_;
        tf.transform.translation.z = 0.0;

        double half_yaw = target_yaw_ * 0.5;
        tf.transform.rotation.w = std::cos(half_yaw);
        tf.transform.rotation.z = std::sin(half_yaw);

        tf_broadcaster_->sendTransform(tf);
    }

    if (check_tf_arrival()) {
        RCLCPP_INFO(this->get_logger(), "TF waypoint reached");
        finish(true, "reached");
    }
}

bool NavigationControl::check_tf_arrival()
{
    try {
        auto t = tf_buffer_->lookupTransform(
            "gripper_frame", "target_frame",
            tf2::TimePointZero, std::chrono::milliseconds(100));

        double dist = std::sqrt(
            t.transform.translation.x * t.transform.translation.x +
            t.transform.translation.y * t.transform.translation.y);

        return dist < 0.01;  // TODO: make configurable
    } catch (const tf2::TransformException &e) {
        return false;
    }
}

// ============================================================
// Mode 1 — nav2 通路
// ============================================================

void NavigationControl::start_nav2_mode()
{
    if (!nav_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(this->get_logger(), "/navigate_to_pose not available");
        finish(false, "nav2 action server not available");
        return;
    }

    // ★ 切回 NAV2 通道，解决 finish() 设 STOP 后下个 waypoint 无法恢复的问题
    {
        auto vc = interfaces_vis::msg::VisControl();
        vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::NAV2);
        vc.move_z = cached_move_z_;
        vc.arm_action = cached_arm_action_;
        vis_control_pub_->publish(vc);
    }

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = target_x_;
    goal_msg.pose.pose.position.y = target_y_;
    goal_msg.pose.pose.position.z = 0.0;

    double half_yaw = target_yaw_ * 0.5;
    goal_msg.pose.pose.orientation.w = std::cos(half_yaw);
    goal_msg.pose.pose.orientation.z = std::sin(half_yaw);

    RCLCPP_INFO(this->get_logger(),
        "Sending nav2 goal: x=%.3f y=%.3f yaw=%.2f",
        target_x_, target_y_, target_yaw_);

    auto send_goal_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_opts.goal_response_callback =
        [this](GoalHandleNavigateToPose::SharedPtr handle) {
            current_goal_handle_ = handle;
        };
    send_goal_opts.feedback_callback =
        std::bind(&NavigationControl::nav2_feedback_callback, this,
                  std::placeholders::_1, std::placeholders::_2);
    send_goal_opts.result_callback =
        std::bind(&NavigationControl::nav2_result_callback, this,
                  std::placeholders::_1);

    nav_client_->async_send_goal(goal_msg, send_goal_opts);
}

void NavigationControl::nav2_feedback_callback(
    GoalHandleNavigateToPose::SharedPtr goal_handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
    (void)goal_handle;
    RCLCPP_DEBUG(this->get_logger(),
        "nav2 feedback: distance_remaining=%.2f", feedback->distance_remaining);
}

void NavigationControl::nav2_result_callback(
    const GoalHandleNavigateToPose::WrappedResult &result)
{
    // poll 或 correction 已经接管,无视 nav2 result
    if (correction_active_ || finished_) return;

    // CANCELED 来自 (a) 我们 send 新 goal 抢占了旧 goal, (b) poll 主动 cancel.
    // 两种情况都不应该再 resend —— 否则会 send→auto-cancel→send 死循环.
    if (result.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_DEBUG(this->get_logger(),
            "nav2 CANCELED (likely preempted by us), ignore");
        return;
    }

    // ABORTED 完全忽略 —— nav2 因为 chassis 太慢/cost too high 等等情况会很快报 ABORTED,
    // resend 又会触发同样路径,造成 5ms 死循环和抽风旋转.
    // 让 poll 在 service 等待循环里看 pose 自然判断到点 / waypoint_timeout 兜底.
    if (result.code == rclcpp_action::ResultCode::ABORTED) {
        RCLCPP_DEBUG(this->get_logger(),
            "nav2 ABORTED, ignore (let poll or timeout handle)");
        return;
    }

    RCLCPP_INFO(this->get_logger(),
        "nav2 result code=%d (poll missed window)", static_cast<int>(result.code));

    // 节流闭包: 1s 内重发会被丢弃,等下次 result 再说
    auto try_resend = [this]() {
        auto now = this->now();
        if (last_resend_time_.nanoseconds() != 0 &&
            (now - last_resend_time_).seconds() < kResendMinIntervalSec) {
            RCLCPP_DEBUG(this->get_logger(),
                "resend skipped (< %.1fs since last)", kResendMinIntervalSec);
            return;
        }
        last_resend_time_ = now;
        start_nav2_mode();
    };

    double cx, cy, cyaw;
    if (!get_current_pose(cx, cy, cyaw)) {
        RCLCPP_WARN(this->get_logger(), "Cannot get TF pose - retry nav2");
        try_resend();
        return;
    }

    double dist = std::hypot(target_x_ - cx, target_y_ - cy);
    double dyaw = std::atan2(std::sin(target_yaw_ - cyaw),
                             std::cos(target_yaw_ - cyaw));

    const bool needs_correction = is_precision_action(action_);

    if (needs_correction) {
        // G3 直接 finish (action=9 除外,需 visual_servo); 否则走 track_yaw
        if (dist < pass_dist_ && std::abs(dyaw) < pass_yaw_ && action_ != 9) {
            RCLCPP_INFO(this->get_logger(),
                "In G3 via nav2 result (d=%.3f dyaw=%.1fdeg)",
                dist, dyaw * 180.0 / M_PI);
            finish(true, "in G3 via nav2 result");
        } else if (dist < arrive_dist_ && std::abs(dyaw) < arrive_yaw_) {
            RCLCPP_INFO(this->get_logger(),
                "In G1 via nav2 result (d=%.3f dyaw=%.1fdeg), start track_yaw correction",
                dist, dyaw * 180.0 / M_PI);
            start_correction_track_yaw();
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Out of G1 (d=%.3f dyaw=%.1fdeg), resend nav2 goal",
                dist, dyaw * 180.0 / M_PI);
            try_resend();
        }
    } else {
        // 中间点: 在 G1 内直接 finish; 否则重发
        if (dist < arrive_dist_ && std::abs(dyaw) < arrive_yaw_) {
            RCLCPP_INFO(this->get_logger(),
                "In G1 via nav2 result (d=%.3f dyaw=%.1fdeg), intermediate done",
                dist, dyaw * 180.0 / M_PI);
            finish(true, "in G1 via nav2 result");
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Out of G1 (d=%.3f dyaw=%.1fdeg), resend nav2 goal",
                dist, dyaw * 180.0 / M_PI);
            try_resend();
        }
    }
}

bool NavigationControl::is_precision_action(int /*action*/) const
{
    // action==0 也用 G1+G4 流程,与 !=0 的 G2+G3 一致
    return true;
}

// ============================================================
// 矫正
// ============================================================

// action=0 lite: 只旋转到目标 yaw,不跑完整 3-phase
void NavigationControl::start_correction_lite()
{
    correction_active_ = true;

    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::SIMPLE);
    vc.move_z = cached_move_z_;
    vc.arm_action = cached_arm_action_;
    vis_control_pub_->publish(vc);

    RCLCPP_INFO(this->get_logger(), "Lite correction: rotate to target yaw");
    std::thread t([this]() {
        rotate_to_absolute_yaw(target_yaw_, g4_yaw_);
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
        correction_active_ = false;
        {
            auto msg = std_msgs::msg::String();
            msg.data = "fine_done";
            correction_phase_pub_->publish(msg);
        }
        finish(true, "lite ok");
    });
    t.detach();
}

// action!=0 track_yaw: 先转 yaw,再平移+锁 yaw (麦轮同时补偿微小角偏差)
void NavigationControl::start_correction_track_yaw()
{
    correction_active_ = true;

    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::SIMPLE);
    vc.move_z = cached_move_z_;
    vc.arm_action = cached_arm_action_;
    vis_control_pub_->publish(vc);

    RCLCPP_INFO(this->get_logger(), "Track-yaw correction: yaw align + move with yaw lock");
    std::thread t([this]() {
        if (!rotate_to_absolute_yaw(target_yaw_, pass_yaw_)) {
            RCLCPP_WARN(this->get_logger(), "Track-yaw: yaw align failed");
            correction_active_ = false;
            finish(true, "track_yaw yaw align failed");
            return;
        }
        // 粗校准完成: yaw 已大致对齐，位置准备推进
        {
            auto msg = std_msgs::msg::String();
            msg.data = "coarse_done";
            correction_phase_pub_->publish(msg);
            RCLCPP_INFO(this->get_logger(), "Track-yaw coarse_done");
        }

        if (!move_forward_with_yaw_track(target_x_, target_y_, target_yaw_,
                                         pass_dist_, pass_yaw_)) {
            RCLCPP_WARN(this->get_logger(), "Track-yaw: move failed");
            correction_active_ = false;
            finish(true, "track_yaw move failed");
            return;
        }
        for (int i = 0; i < 5; i++) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        // 精校准完成
        {
            auto msg = std_msgs::msg::String();
            msg.data = "fine_done";
            correction_phase_pub_->publish(msg);
            RCLCPP_INFO(this->get_logger(), "Track-yaw fine_done");
        }

        // action=9: visual_servo 接管
        if (action_ == 9) {
            RCLCPP_INFO(this->get_logger(), "Track-yaw done, handoff to visual_servo");
            handoff_to_visual_servo();
            if (wait_visual_convergence()) {
                finish(true, "visual servo converged");
            } else {
                finish(true, "visual servo timeout");
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "Track-yaw correction complete");
            finish(true, "track_yaw ok");
        }
    });
    t.detach();
}

// 平移 + 锁 yaw: 同时发 linear.x 和 angular.z,麦轮可解析
bool NavigationControl::move_forward_with_yaw_track(double target_x, double target_y,
                                                    double target_yaw,
                                                    double pass_dist, double pass_yaw)
{
    auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long>(phase_timeout_sec_ * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (finished_) { cmd_vel_pub_->publish(geometry_msgs::msg::Twist()); return false; }
        double cx, cy, cyaw;
        if (!get_current_pose(cx, cy, cyaw)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        double dx = target_x - cx;
        double dy = target_y - cy;
        double dist = std::sqrt(dx * dx + dy * dy);
        double yaw_err = std::atan2(std::sin(target_yaw - cyaw), std::cos(target_yaw - cyaw));

        if (dist < pass_dist && std::abs(yaw_err) < pass_yaw) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            return true;
        }

        geometry_msgs::msg::Twist twist;
        // 将误差分解到车体坐标系: dx_body(前/后) dy_body(左/右)
        double dx_body =  std::cos(cyaw) * dx + std::sin(cyaw) * dy;
        double dy_body = -std::sin(cyaw) * dx + std::cos(cyaw) * dy;
        // P 控制: 前后 + 横移同时发, 麦轮天然支持
        twist.linear.x = std::clamp(dx_body * kp_dist_, -eff_x_speed(), eff_x_speed());
        twist.linear.y = std::clamp(dy_body * kp_dist_, -eff_x_speed(), eff_x_speed());
        // 角速度 P 控制: yaw_err → angular.z
        double angular = yaw_track_kp_ * yaw_err;
        double angular_limit = eff_yaw_speed() * 0.5;
        twist.angular.z = std::clamp(angular, -angular_limit, angular_limit);
        cmd_vel_pub_->publish(twist);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
    RCLCPP_WARN(this->get_logger(),
        "move_forward_with_yaw_track timed out (>%.0fs)", phase_timeout_sec_);
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return false;
}

void NavigationControl::start_correction()
{
    correction_active_ = true;

    // 通知 bridge 切到 channel 1 (/simple_cmd_vel), 跟 nav2 (/nav_cmd_vel, channel 0) 隔开,
    // mapper 下一个 waypoint 起 nav 时会重置回 channel 0
    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::SIMPLE);
    vc.move_z = cached_move_z_;
    vc.arm_action = cached_arm_action_;
    vis_control_pub_->publish(vc);

    std::thread t(&NavigationControl::correction_thread, this);
    t.detach();
}

void NavigationControl::correction_thread()
{
    bool is_weapon = (action_ == 9);
    double phase_yaw = is_weapon ? g5_yaw_ : pass_yaw_;
    double phase_dist = is_weapon ? g5_dist_ : pass_dist_;

    RCLCPP_INFO(this->get_logger(),
        "Correction phase1: rotate to heading (thresh=%.1fdeg)",
        phase_yaw * 180.0 / M_PI);
    if (!rotate_to_heading(target_x_, target_y_, phase_yaw)) {
        RCLCPP_WARN(this->get_logger(), "Correction aborted at phase1");
        correction_active_ = false;
        finish(true, "correction phase1 failed");
        return;
    }

    RCLCPP_INFO(this->get_logger(),
        "Correction phase2: move forward (thresh=%.3fm)", phase_dist);
    if (!move_forward_to_point(target_x_, target_y_, phase_dist)) {
        RCLCPP_WARN(this->get_logger(), "Correction aborted at phase2");
        correction_active_ = false;
        finish(true, "correction phase2 failed");
        return;
    }

    // 粗校准完成: 位置已锁定，通知 mapper 可发 move_z
    {
        auto msg = std_msgs::msg::String();
        msg.data = "coarse_done";
        correction_phase_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Correction coarse_done");
    }

    RCLCPP_INFO(this->get_logger(),
        "Correction phase3: rotate to final yaw (thresh=%.1fdeg)",
        phase_yaw * 180.0 / M_PI);
    if (!rotate_to_absolute_yaw(target_yaw_, phase_yaw)) {
        RCLCPP_WARN(this->get_logger(), "Correction aborted at phase3");
        correction_active_ = false;
        finish(true, "correction phase3 failed");
        return;
    }

    for (int i = 0; i < 5; i++) {
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // 精校准完成: yaw 已对齐，通知 mapper 可清零 move_z
    {
        auto msg = std_msgs::msg::String();
        msg.data = "fine_done";
        correction_phase_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Correction fine_done");
    }

    if (is_weapon) {
        RCLCPP_INFO(this->get_logger(),
            "G5 reached (d<%.3f yaw<%.1fdeg), handoff to visual_servo",
            phase_dist, phase_yaw * 180.0 / M_PI);
        handoff_to_visual_servo();
        if (wait_visual_convergence()) {
            finish(true, "visual servo converged");
        } else {
            finish(true, "visual servo timeout");
        }
    } else {
        RCLCPP_INFO(this->get_logger(), "Correction complete (G3)");
        finish(true, "nav2 ok");
    }
    correction_active_ = false;
}

bool NavigationControl::get_current_pose(double &x, double &y, double &yaw)
{
    try {
        auto t = tf_buffer_->lookupTransform(
            "map", robot_base_frame_, tf2::TimePointZero, std::chrono::milliseconds(200));
        x = t.transform.translation.x;
        y = t.transform.translation.y;
        tf2::Quaternion q(t.transform.rotation.x, t.transform.rotation.y,
                         t.transform.rotation.z, t.transform.rotation.w);
        double roll, pitch;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        return true;
    } catch (const tf2::TransformException &e) {
        return false;
    }
}

bool NavigationControl::rotate_to_heading(double target_x, double target_y,
                                          double pass_yaw)
{
    auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long>(phase_timeout_sec_ * 1000));
    bool in_fine_zone = false;  // 迟滞: 一旦靠近就不再退回全速
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (finished_) { cmd_vel_pub_->publish(geometry_msgs::msg::Twist()); return false; }
        double cx, cy, cyaw;
        if (!get_current_pose(cx, cy, cyaw)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        double heading = std::atan2(target_y - cy, target_x - cx);
        double err = std::atan2(std::sin(heading - cyaw), std::cos(heading - cyaw));
        if (std::abs(err) < pass_yaw) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            return true;
        }
        geometry_msgs::msg::Twist twist;
        double abs_err = std::abs(err);
        // 迟滞死区: 一旦进入精细区就不再退回全速,避免过冲→反向→过冲
        if (!in_fine_zone && abs_err > trig_yaw_) {
            twist.angular.z = (err > 0 ? 1.0 : -1.0) * eff_yaw_speed();
        } else {
            in_fine_zone = true;
            // 比例减速 + 钳位，防止过冲后无上限输出导致震荡
            double prop = err * (eff_yaw_speed() / trig_yaw_);
            twist.angular.z = std::clamp(prop, -eff_yaw_speed(), eff_yaw_speed());
        }
        cmd_vel_pub_->publish(twist);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
    RCLCPP_WARN(this->get_logger(),
        "rotate_to_heading timed out (>%.0fs)", phase_timeout_sec_);
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return false;
}

bool NavigationControl::move_forward_to_point(double target_x, double target_y,
                                              double pass_dist)
{
    auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long>(phase_timeout_sec_ * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (finished_) { cmd_vel_pub_->publish(geometry_msgs::msg::Twist()); return false; }
        double cx, cy, cyaw;
        if (!get_current_pose(cx, cy, cyaw)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        double dx = target_x - cx;
        double dy = target_y - cy;
        double dist = std::sqrt(dx * dx + dy * dy);
        if (dist < pass_dist) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            return true;
        }
        geometry_msgs::msg::Twist twist;
        // 比例减速: 越近越慢，避免 bang-bang 振荡
        double v = kp_dist_ * dist;
        twist.linear.x = std::clamp(v, 0.03, eff_x_speed());
        cmd_vel_pub_->publish(twist);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
    RCLCPP_WARN(this->get_logger(),
        "move_forward_to_point timed out (>%.0fs)", phase_timeout_sec_);
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return false;
}

bool NavigationControl::rotate_to_absolute_yaw(double target_yaw,
                                               double pass_yaw)
{
    auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long>(phase_timeout_sec_ * 1000));
    bool in_fine_zone = false;  // 迟滞: 一旦靠近就不再退回全速
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (finished_) { cmd_vel_pub_->publish(geometry_msgs::msg::Twist()); return false; }
        double cx, cy, cyaw;
        if (!get_current_pose(cx, cy, cyaw)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        double err = std::atan2(std::sin(target_yaw - cyaw), std::cos(target_yaw - cyaw));
        if (std::abs(err) < pass_yaw) {
            cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
            return true;
        }
        geometry_msgs::msg::Twist twist;
        double abs_err = std::abs(err);
        // 迟滞死区: 一旦进入精细区就不再退回全速,避免过冲→反向→过冲
        if (!in_fine_zone && abs_err > trig_yaw_) {
            twist.angular.z = (err > 0 ? 1.0 : -1.0) * eff_yaw_speed();
        } else {
            in_fine_zone = true;
            // 比例减速 + 钳位，防止过冲后无上限输出导致震荡
            double prop = err * (eff_yaw_speed() / trig_yaw_);
            twist.angular.z = std::clamp(prop, -eff_yaw_speed(), eff_yaw_speed());
        }
        cmd_vel_pub_->publish(twist);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }
    RCLCPP_WARN(this->get_logger(),
        "rotate_to_absolute_yaw timed out (>%.0fs)", phase_timeout_sec_);
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return false;
}

// ============================================================
// Visual servo handoff (action=9)
// ============================================================

void NavigationControl::handoff_to_visual_servo()
{
    // 1. Switch bridge to VISION channel
    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = static_cast<int8_t>(CmdVelChannel::VISION);
    vc.move_z = cached_move_z_;
    vc.arm_action = cached_arm_action_;
    vis_control_pub_->publish(vc);
    RCLCPP_INFO(this->get_logger(), "Bridge switched to VISION (ch=3)");

    // 2. Enable visual_servo
    if (!visual_servo_client_->wait_for_service(std::chrono::seconds(2))) {
        RCLCPP_WARN(this->get_logger(),
            "visual_servo /enable service not available");
        return;
    }

    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = true;
    auto future = visual_servo_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(1)) == std::future_status::ready) {
        RCLCPP_INFO(this->get_logger(),
            "visual_servo enabled: %s", future.get()->message.c_str());
    } else {
        RCLCPP_WARN(this->get_logger(), "visual_servo enable request timed out");
    }
}

bool NavigationControl::wait_visual_convergence()
{
    RCLCPP_INFO(this->get_logger(),
        "Waiting for visual servo convergence (timeout=%.0fs)", phase_timeout_sec_);

    visual_converged_ = false;  // reset

    auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<long>(phase_timeout_sec_ * 1000));

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (finished_) return false;
        if (visual_converged_) {
            RCLCPP_INFO(this->get_logger(), "Visual servo converged");
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    RCLCPP_WARN(this->get_logger(), "Visual servo convergence timeout");
    return false;
}

// ============================================================
// Config
// ============================================================

void NavigationControl::load_yaml_config()
{
    try {
        std::string yaml_path = this->get_parameter("yaml_config_path").as_string();
        if (yaml_path.empty() || yaml_path.find("init_node") != std::string::npos) {
            yaml_path = wuer_config::config_path("mapper_vision.yaml");
        }

        YAML::Node config = YAML::LoadFile(yaml_path);
        auto root = config["mapper_vision"];

        if (auto corr = root["correction"]) {
            if (corr["x_speed"])      x_speed_ = corr["x_speed"].as<double>();
            if (corr["yaw_speed"])    yaw_speed_ = corr["yaw_speed"].as<double>();
            if (corr["arrive_dist"])  arrive_dist_ = corr["arrive_dist"].as<double>();
            if (corr["arrive_yaw"])   arrive_yaw_ = corr["arrive_yaw"].as<double>() * M_PI / 180.0;
            if (corr["trig_dist"])    trig_dist_ = corr["trig_dist"].as<double>();
            if (corr["trig_yaw"])     trig_yaw_ = corr["trig_yaw"].as<double>() * M_PI / 180.0;
            if (corr["pass_dist"])    pass_dist_ = corr["pass_dist"].as<double>();
            if (corr["pass_yaw"])     pass_yaw_ = corr["pass_yaw"].as<double>() * M_PI / 180.0;
            if (corr["g4_dist"])   g4_dist_ = corr["g4_dist"].as<double>();
            if (corr["g4_yaw"])    g4_yaw_  = corr["g4_yaw"].as<double>() * M_PI / 180.0;
            if (corr["g5_dist"])   g5_dist_ = corr["g5_dist"].as<double>();
            if (corr["g5_yaw"])    g5_yaw_  = corr["g5_yaw"].as<double>() * M_PI / 180.0;
            if (corr["phase_timeout_sec"]) phase_timeout_sec_ = corr["phase_timeout_sec"].as<double>();
            if (corr["yaw_track_kp"])    yaw_track_kp_ = corr["yaw_track_kp"].as<double>();
            if (corr["kp_dist"])         kp_dist_ = corr["kp_dist"].as<double>();
            RCLCPP_INFO(this->get_logger(),
                "Loaded correction params: x_spd=%.1f yaw_spd=%.1f "
                "G1(arrive)=%.2f/%.1fdeg G2(trig)=%.2f/%.1fdeg G3(pass)=%.2f/%.1fdeg "
                "G4(lite)=%.2f/%.1fdeg G5(visual)=%.2f/%.1fdeg "
                "track_yaw(kp_yaw=%.1f kp_dist=%.1f) phase_timeout=%.1fs",
                x_speed_, yaw_speed_,
                arrive_dist_, arrive_yaw_ * 180.0 / M_PI,
                trig_dist_, trig_yaw_ * 180.0 / M_PI,
                pass_dist_, pass_yaw_ * 180.0 / M_PI,
                g4_dist_, g4_yaw_ * 180.0 / M_PI,
                g5_dist_, g5_yaw_ * 180.0 / M_PI,
                yaw_track_kp_, kp_dist_, phase_timeout_sec_);
        }

        if (root["waypoint_timeout_sec"]) {
            waypoint_timeout_sec_ = root["waypoint_timeout_sec"].as<long>();
        }
        RCLCPP_INFO(this->get_logger(),
            "waypoint_timeout = %lds", waypoint_timeout_sec_);

        if (auto off = root["target_offset"]) {
            if (off["x"])   offset_x_ = off["x"].as<double>();
            if (off["y"])   offset_y_ = off["y"].as<double>();
            if (off["yaw"]) offset_yaw_ = off["yaw"].as<double>() * M_PI / 180.0;

            // YAML 值直接使用, 不做队别翻转 (标定是物理实测)
            RCLCPP_INFO(this->get_logger(),
                "target_offset: x=%.3f y=%.3f yaw=%.1fdeg",
                offset_x_, offset_y_, offset_yaw_ * 180.0 / M_PI);

            // 发布静态 TF: map → field
            // field原点在map系 = (-offset_x, -offset_y), 旋转 = -offset_yaw
            {
                geometry_msgs::msg::TransformStamped tf;
                tf.header.stamp = this->now();
                tf.header.frame_id = "map";
                tf.child_frame_id = "field";
                tf.transform.translation.x = -offset_x_;
                tf.transform.translation.y = -offset_y_;
                tf.transform.translation.z = 0.0;
                double half = offset_yaw_ * 0.5;
                tf.transform.rotation.x = 0.0;
                tf.transform.rotation.y = 0.0;
                tf.transform.rotation.z = std::sin(half);
                tf.transform.rotation.w = std::cos(half);
                tf_broadcaster_->sendTransform(tf);
                RCLCPP_INFO(this->get_logger(),
                    "Published static TF map->field: trans=(%.3f,%.3f) yaw=%.1fdeg",
                    -offset_x_, -offset_y_, offset_yaw_ * 180.0 / M_PI);
            }
        }
    } catch (const std::exception &e) {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load YAML config: %s, using defaults", e.what());
    }
}

}  // namespace navigation_control

RCLCPP_COMPONENTS_REGISTER_NODE(navigation_control::NavigationControl)
