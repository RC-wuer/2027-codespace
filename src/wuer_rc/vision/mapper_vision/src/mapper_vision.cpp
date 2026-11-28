#include "wuer_config/paths.hpp"
#include "mapper_vision/mapper_vision.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <cstdint>
#include <cstdlib>
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <std_srvs/srv/trigger.hpp>
#include "interfaces_vis/shared_constants.hpp"

namespace mapper_vision
{

namespace topic = interfaces_vis::constants::topic;
namespace service = interfaces_vis::constants::service;
using interfaces_vis::constants::CmdVelChannel;
using interfaces_vis::constants::ArmAction;
using interfaces_vis::constants::MoveZ;
using interfaces_vis::constants::ActionCode;
using interfaces_vis::constants::NavMode;

static int8_t to_chan(CmdVelChannel ch) { return static_cast<int8_t>(ch); }
static int8_t to_arm(ArmAction a)    { return static_cast<int8_t>(a); }
static int8_t to_mz(MoveZ z)        { return static_cast<int8_t>(z); }
static int8_t to_act(ActionCode a)  { return static_cast<int8_t>(a); }
static int8_t to_mode(NavMode m)    { return static_cast<int8_t>(m); }

// ================================================================
// VisControl 辅助构造函数 — 消除 10+ 处重复的 channel + keep 模式
// ================================================================

interfaces_vis::msg::VisControl MapperVision::make_default_vc() const
{
    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = effective_channel_;  // 沿用当前通道, 不在矫正中误切
    vc.move_z     = effective_move_z_;
    vc.arm_action = effective_arm_action_;
    return vc;
}

interfaces_vis::msg::VisControl MapperVision::make_stop_vc() const
{
    auto vc = interfaces_vis::msg::VisControl();
    vc.cmd_vel_channel = to_chan(CmdVelChannel::STOP);
    vc.move_z     = effective_move_z_;
    vc.arm_action = effective_arm_action_;
    return vc;
}

MapperVision::MapperVision(const rclcpp::NodeOptions &options)
    : Node("mapper_vision", options)
{
    this->declare_parameter<bool>("is_red", true);
    this->declare_parameter<int>("nav_mode", to_mode(NavMode::NAV2));
    this->declare_parameter<std::string>("mapper_yaml_path", "");
    this->declare_parameter<int>("replan_seq", 0);

    nav_mode_ = this->get_parameter("nav_mode").as_int();

    // 从 YAML 预读 is_red 并设参 (必须在 add_on_set_parameters_callback 之前)
    try {
        std::string yp = this->get_parameter("mapper_yaml_path").as_string();
        if (yp.empty() || yp.find("init_node") != std::string::npos)
            yp = wuer_config::config_path("mapper_vision.yaml");
        auto root = YAML::LoadFile(yp)["mapper_vision"];
        if (root["is_red"]) {
            bool yr = root["is_red"].as<bool>();
            this->set_parameter(rclcpp::Parameter("is_red", yr));
            RCLCPP_INFO(this->get_logger(), "Preset is_red=%s from YAML", yr ? "RED" : "BLUE");
        }
    } catch (...) {}

    // is_red / replan_seq 参数变化时 replan
    // NOTE: replan_seq 只增不减, 避免在回调内调 set_parameter (ROS2 死锁)
    param_cb_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
            bool replan_needed = false;
            for (const auto &p : params) {
                if (p.get_name() == "is_red") {
                    RCLCPP_INFO(this->get_logger(), "is_red changed to %s",
                                p.as_bool() ? "RED" : "BLUE");
                    replan_needed = true;
                }
                if (p.get_name() == "replan_seq") {
                    RCLCPP_INFO(this->get_logger(), "replan_seq=%ld → re-reading YAML", p.as_int());
                    load_yaml_config();
                    replan_needed = true;
                }
            }
            if (replan_needed) {
                replan_area1();
                replan_area2();
                replan_area3();
            }
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            return result;
        });

    // ---- /map → 转发 ----
    map_sub_ = this->create_subscription<interfaces_vis::msg::MapArea2>(
        topic::MAP, 10,
        std::bind(&MapperVision::map_callback, this, std::placeholders::_1));

    // transient_local: late subscribers (GUI) get the most recent map
    rclcpp::QoS map_qos = rclcpp::QoS(10).reliable().transient_local();
    map_area1_pub_ = this->create_publisher<interfaces_vis::msg::MapArea1>(
        topic::MAP_AREA1, map_qos);

    map_area2_pub_ = this->create_publisher<interfaces_vis::msg::MapArea2>(
        topic::MAP_AREA2, map_qos);

    map_area3_pub_ = this->create_publisher<interfaces_vis::msg::MapArea3>(
        topic::MAP_AREA3, map_qos);

    // ---- vision_control 控制 (action 特定动作) ----
    vis_control_pub_ = this->create_publisher<interfaces_vis::msg::VisControl>(
        topic::VIS_CONTROL, 10);

    // ---- 对外暴露 mapper 当前状态 ----
    mapper_state_pub_ = this->create_publisher<interfaces_vis::msg::MapperState>(
        topic::MAPPER_STATE,
        rclcpp::QoS(10).reliable().transient_local());

    // ---- 路径点发给 GUI 显示 ----
    waypoint_list_pub_ = this->create_publisher<interfaces_vis::msg::WaypointList>(
        "/gui/waypoints", 10);

    // ---- 6段 detail_path 订阅 ----
    auto qos = rclcpp::QoS(10).reliable().transient_local();

    detail_path_area1_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA1, qos,
        std::bind(&MapperVision::detail_path_area1_callback, this, std::placeholders::_1));

    detail_path_area2_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA2, qos,
        std::bind(&MapperVision::detail_path_area2_callback, this, std::placeholders::_1));

    detail_path_area3_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA3, qos,
        std::bind(&MapperVision::detail_path_area3_callback, this, std::placeholders::_1));

    detail_path_a1_to_a2_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA1_TO_AREA2, qos,
        std::bind(&MapperVision::detail_path_a1_to_a2_callback, this, std::placeholders::_1));

    detail_path_a2_to_a3_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA2_TO_AREA3, qos,
        std::bind(&MapperVision::detail_path_a2_to_a3_callback, this, std::placeholders::_1));

    detail_path_a3_to_finish_sub_ = this->create_subscription<interfaces_vis::msg::DetailPointsMSG>(
        topic::MAPPER_DETAIL_PATH_AREA3_TO_FINISH, qos,
        std::bind(&MapperVision::detail_path_a3_to_finish_callback, this, std::placeholders::_1));

    // ---- 服务 ----
    set_map_srv_ = this->create_service<interfaces_vis::srv::SetMap>(
        service::MAPPER_SET_MAP,
        std::bind(&MapperVision::set_map_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    start_nav_srv_ = this->create_service<interfaces_vis::srv::StartNav>(
        service::MAPPER_START_NAV,
        std::bind(&MapperVision::start_nav_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    // ---- ControlCallback 订阅 (下位机回馈) ----
    control_callback_sub_ = this->create_subscription<interfaces_vis::msg::ControlCallback>(
        topic::CONTROL_CALLBACK, 10,
        [this](const interfaces_vis::msg::ControlCallback::SharedPtr msg) {
            this->on_action_success(msg->action_success);
        });

    // ---- 矫正阶段监听: 粗校/精校完成时精准控制 move_z ----
    correction_phase_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/navigation/correction_phase", 10,
        std::bind(&MapperVision::correction_phase_callback, this,
                  std::placeholders::_1));

    // ---- 手动触发 action 完成 (测试用) ----
    action_done_srv_ = this->create_service<interfaces_vis::srv::ActionDone>(
        service::MAPPER_ACTION_DONE,
        std::bind(&MapperVision::action_done_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    trigger_action_srv_ = this->create_service<interfaces_vis::srv::TriggerAction>(
        service::TRIGGER_ACTION,
        std::bind(&MapperVision::trigger_action_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    cancel_nav_srv_ = this->create_service<interfaces_vis::srv::CancelNav>(
        service::CANCEL_NAV,
        std::bind(&MapperVision::cancel_nav_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    skip_waypoint_srv_ = this->create_service<interfaces_vis::srv::SkipWaypoint>(
        service::SKIP_WAYPOINT,
        std::bind(&MapperVision::skip_waypoint_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    // ---- navigation_control service client ----
    nav_wp_cli_ = this->create_client<interfaces_vis::srv::NavigateWaypoint>(
        service::NAVIGATE_WAYPOINT);

    // ---- node_server client (for pre-triggering vision group) ----
    nav_skip_cli_ = this->create_client<std_srvs::srv::Trigger>(
        "/navigation/skip");

    manage_node_cli_ = this->create_client<interfaces_vis::srv::NodeServer>(
        "/manage_node");

    load_yaml_config();

    // 延后 2s 做首次 replan,确保 mapper_area1/2/3 plugin 已加载并完成 subscribe
    initial_replan_timer_ = this->create_wall_timer(
        std::chrono::seconds(2),
        [this]() {
            replan_area1();
            replan_area2();
            replan_area3();
            initial_replan_timer_->cancel();
            initial_replan_timer_.reset();
            RCLCPP_INFO(this->get_logger(), "Initial replan fired (delayed 2s)");
        });

    RCLCPP_INFO(this->get_logger(), "mapper_vision ready (nav_mode=%d), replan scheduled in 2s", nav_mode_);
}

// ============================================================
// /map → 转发
// ============================================================

void MapperVision::map_callback(const interfaces_vis::msg::MapArea2::SharedPtr msg)
{
    if (nav_active_) {
        RCLCPP_DEBUG(this->get_logger(), "Navigation active, ignoring new map");
        return;
    }

    bool is_red = this->get_parameter("is_red").as_bool();

    RCLCPP_INFO(this->get_logger(),
        "Forwarding map to all areas (team=%s)", is_red ? "RED" : "BLUE");

    map_area2_pub_->publish(*msg);
    replan_area1();
    replan_area3();
}

// ============================================================
// 6段 detail_path 回调
// ============================================================

void MapperVision::detail_path_area1_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    if (msg->detail_points.empty()) {
        RCLCPP_WARN(this->get_logger(), "Received empty path from area1");
        return;
    }
    path_area1_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "Area1 path: %zu pts", path_area1_.size());
    stitch_paths();
}

void MapperVision::detail_path_area2_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    if (msg->detail_points.empty()) {
        RCLCPP_WARN(this->get_logger(), "Received empty path from area2");
        return;
    }
    path_area2_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "Area2 path: %zu pts", path_area2_.size());
    stitch_paths();
}

void MapperVision::detail_path_area3_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    if (msg->detail_points.empty()) {
        RCLCPP_WARN(this->get_logger(), "Received empty path from area3");
        return;
    }
    path_area3_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "Area3 path: %zu pts", path_area3_.size());
    stitch_paths();
}

void MapperVision::detail_path_a1_to_a2_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    path_a1_to_a2_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "A1→A2 transition: %zu pts", path_a1_to_a2_.size());
    stitch_paths();
}

void MapperVision::detail_path_a2_to_a3_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    path_a2_to_a3_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "A2→A3 transition: %zu pts", path_a2_to_a3_.size());
    stitch_paths();
}

void MapperVision::detail_path_a3_to_finish_callback(
    const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg)
{
    path_a3_to_finish_ = msg->detail_points;
    RCLCPP_INFO(this->get_logger(), "A3→Finish transition: %zu pts", path_a3_to_finish_.size());
    stitch_paths();
}

// ============================================================
// 拼合
// ============================================================

void MapperVision::stitch_paths()
{
    full_path_.clear();
    seg_bounds_.clear();
    vision_pre_triggered_ = false;  // 新路径，重新评估摄像头需求

    auto append = [&](const std::vector<interfaces_vis::msg::DetailPoints> &seg,
                      const std::string &name) {
        if (seg.empty()) return;
        SegBound b;
        b.start = full_path_.size();
        b.count = seg.size();
        seg_bounds_[name] = b;
        full_path_.insert(full_path_.end(), seg.begin(), seg.end());
    };

    append(path_area1_,        "area1");
    append(path_a1_to_a2_,     "a1_to_a2");
    append(path_area2_,        "area2");
    append(path_a2_to_a3_,     "a2_to_a3");
    append(path_area3_,        "area3");
    append(path_a3_to_finish_, "a3_to_finish");

    RCLCPP_INFO(this->get_logger(),
        "Stitched full_path_: %zu total pts (%zu segments)",
        full_path_.size(), seg_bounds_.size());
    for (size_t i = 0; i < full_path_.size(); ++i) {
        auto &pt = full_path_[i];
        RCLCPP_INFO(this->get_logger(),
            "  W[%zu] area=%d x=%.1f y=%.1f yaw=%.3f action=%d height=%u",
            i, pt.area, pt.rel_x, pt.rel_y, pt.rel_yaw, pt.action, pt.height);
    }

    publish_waypoints();
}

// ============================================================
// 路径执行 — 异步逐个调 navigation_control
// ============================================================

void MapperVision::start_nav_callback(
    const interfaces_vis::srv::StartNav::Request::SharedPtr request,
    interfaces_vis::srv::StartNav::Response::SharedPtr response)
{
    stitch_paths();

    if (request->area == 1 && path_area1_.empty()) {
        response->success = false;
        response->err_code = 1;
        RCLCPP_WARN(this->get_logger(), "StartNav area1: no path ready");
        return;
    }
    if (request->area == 2 && path_area2_.empty()) {
        response->success = false;
        response->err_code = 1;
        RCLCPP_WARN(this->get_logger(), "StartNav area2: no path ready");
        return;
    }
    if (request->area == 3 && path_area3_.empty()) {
        response->success = false;
        response->err_code = 1;
        RCLCPP_WARN(this->get_logger(), "StartNav area3: no path ready");
        return;
    }
    if (request->area < 1 || request->area > 6) {
        response->success = false;
        response->err_code = 3;
        RCLCPP_WARN(this->get_logger(), "StartNav invalid area=%d", request->area);
        return;
    }
    if (nav_active_) {
        response->success = false;
        response->err_code = 2;
        RCLCPP_WARN(this->get_logger(), "StartNav: already navigating");
        return;
    }

    nav_active_ = true;
    current_nav_area_ = request->area;

    if (request->area == 1) {
        current_step_index_ = seg_bounds_["area1"].start;
    } else if (request->area == 2) {
        current_step_index_ = seg_bounds_["area2"].start;
    } else if (request->area == 3) {
        current_step_index_ = seg_bounds_["a2_to_a3"].start;
    } else if (request->area == 4) {
        current_step_index_ = seg_bounds_["area3"].start;
    } else if (request->area == 5) {
        // RETRY 1: 从 area1 第一个点启动
        current_step_index_ = seg_bounds_["area1"].start;
    } else {
        // RETRY 2: 从 a2_to_a3 第三个点(index=2)启动
        current_step_index_ = seg_bounds_["a2_to_a3"].start + 2;
    }

    response->success = true;
    response->err_code = 0;
    RCLCPP_INFO(this->get_logger(),
        "StartNav area%d from step %zu: %zu pts remaining",
        request->area, current_step_index_,
        full_path_.size() - current_step_index_);

    publish_vis_control(make_default_vc());
    publish_state(interfaces_vis::msg::MapperState::MAPPING);
    process_next_waypoint();
}

void MapperVision::ensure_vision_running()
{
    if (vision_pre_triggered_) return;

    // 只看当前点和下一点，避免过早预热占据 GPU 显存
    bool need_camera = false;
    size_t end = std::min(current_step_index_ + 2, full_path_.size());
    for (size_t i = current_step_index_; i < end; ++i) {
        if (full_path_[i].action == to_act(ActionCode::GRAB_WEAPON)) {
            need_camera = true;
            break;
        }
    }
    if (!need_camera) return;

    RCLCPP_INFO(this->get_logger(), "Pre-triggering vision group (action=9 ahead)");

    if (!manage_node_cli_->wait_for_service(std::chrono::seconds(1))) {
        RCLCPP_WARN(this->get_logger(), "manage_node service not available, cannot pre-trigger vision");
        return;
    }

    auto req = std::make_shared<interfaces_vis::srv::NodeServer::Request>();
    req->package_name = "vision";
    req->node_name = "";
    req->as_plugin = false;
    req->action = 4;  // start group

    manage_node_cli_->async_send_request(req,
        [this](rclcpp::Client<interfaces_vis::srv::NodeServer>::SharedFuture future) {
            if (future.get()->success) {
                RCLCPP_INFO(this->get_logger(), "Vision group pre-triggered successfully");
            } else {
                RCLCPP_WARN(this->get_logger(), "Vision group pre-trigger failed");
            }
        });

    vision_pre_triggered_ = true;
}

// ================================================================
// 路径执行主循环 — 逐个路点异步推进
//
//   process_next_waypoint()            navigation_control
//        ↓                                  ↓
//   发 VisControl (通道 + keep)        收到 NavigateWaypoint 请求
//   检查 action 类型                    导航到目标点
//     - PAUSE_WAIT → STOP + ack        (3-phase 矫正 / lite)
//     - MOVE_Z → 设 waiting            矫正完成
//     - 其他 → 发 nav 请求                   ↓
//        ↓                           finish() → STOP
//   on_waypoint_done() ←──────────────────┘
//        ↓
//   根据 action 分支:
//     - specific → trigger_action → 等 ack → 推进
//     - SLEEP_90S → 90s → 推进
//     - MOVE_Z → 矫正回调处理 / fallback → 推进
//     - action=0 → 直接推进
// ================================================================

void MapperVision::process_next_waypoint()
{
    if (current_step_index_ >= full_path_.size()) {
        RCLCPP_INFO(this->get_logger(), "All waypoints completed");
        full_path_.clear();
        nav_active_ = false;
        publish_state(interfaces_vis::msg::MapperState::FINISHED);
        return;
    }

    // 提前预热：路径上有 action=9 就现在启动 vision 组
    ensure_vision_running();

    // 每步开始时刷新 VisControl: 通道 + 保持 move_z/arm_action
    publish_vis_control(make_default_vc());

    auto &dp = full_path_[current_step_index_];

    if (dp.action == to_act(ActionCode::PAUSE_WAIT)) {
        RCLCPP_INFO(this->get_logger(),
            "Waypoint[%zu/%zu] action=PAUSE_WAIT: pause-and-wait (skip nav)",
            current_step_index_, full_path_.size());
        publish_vis_control(make_stop_vc());
        publish_state(interfaces_vis::msg::MapperState::CONTROLLED);
        waiting_for_ack_ = true;
        return;
    }

    if (!nav_wp_cli_->wait_for_service(std::chrono::seconds(2))) {
        RCLCPP_ERROR(this->get_logger(), "navigation_control not available");
        full_path_.clear();
        nav_active_ = false;
        return;
    }

    auto req = std::make_shared<interfaces_vis::srv::NavigateWaypoint::Request>();
    req->target_x = dp.rel_x / 1000.0;
    req->target_y = dp.rel_y / 1000.0;
    req->target_yaw = dp.rel_yaw;
    req->area = dp.area;
    req->mode = nav_mode_;
    req->action = dp.action;
    // Area 2 台阶区降速
    req->override_x_speed = 0.0;
    req->override_yaw_speed = 0.0;
    req->override_nav2_linear_max = 0.0;
    if (dp.area == 2) {
        req->override_x_speed = 0.15;
        req->override_yaw_speed = 0.5;
    }

    // MOVE_Z_UP/DOWN: 设置等待状态, 矫正阶段完成时精准控制 move_z
    int dp_action = dp.action;
    if (dp_action == to_act(ActionCode::MOVE_Z_UP) ||
        dp_action == to_act(ActionCode::MOVE_Z_DOWN)) {
        waiting_for_move_z_ = true;
        pending_move_z_ = (dp_action == to_act(ActionCode::MOVE_Z_UP))
            ? to_mz(MoveZ::UP) : to_mz(MoveZ::DOWN);
        // 跨台阶: 下一个 waypoint 的高度与当前不同 (入场点高度=0, 台阶点高度≥200)
        if (current_step_index_ + 1 < full_path_.size()) {
            cross_step_ = (full_path_[current_step_index_ + 1].height != dp.height);
        } else {
            cross_step_ = false;
        }
        RCLCPP_INFO(this->get_logger(),
            "MOVE_Z: pending=%d cross_step=%d (cur_h=%d next_h=%d)",
            pending_move_z_, cross_step_, dp.height,
            (current_step_index_ + 1 < full_path_.size())
                ? full_path_[current_step_index_ + 1].height : -1);
    }

    RCLCPP_INFO(this->get_logger(),
        "Waypoint[%zu/%zu]: x=%.3f y=%.3f yaw=%.2f action=%d",
        current_step_index_, full_path_.size(),
        req->target_x, req->target_y, req->target_yaw, req->action);

    nav_wp_cli_->async_send_request(req,
        std::bind(&MapperVision::on_waypoint_done, this, std::placeholders::_1));
}

void MapperVision::on_waypoint_done(
    rclcpp::Client<interfaces_vis::srv::NavigateWaypoint>::SharedFuture future)
{
    auto result = future.get();

    if (!result->success) {
        if (result->message == "timeout" && current_nav_area_ >= 1 && current_nav_area_ <= 3) {
            RCLCPP_WARN(this->get_logger(),
                "Waypoint[%zu] nav2 timeout — restart via start_nav area=%d",
                current_step_index_, current_nav_area_);
            int area = current_nav_area_;
            nav_active_ = false;
            auto req = std::make_shared<interfaces_vis::srv::StartNav::Request>();
            req->area = area;
            auto resp = std::make_shared<interfaces_vis::srv::StartNav::Response>();
            start_nav_callback(req, resp);
            return;
        }

        RCLCPP_ERROR(this->get_logger(),
            "Waypoint[%zu] failed: %s", current_step_index_, result->message.c_str());
        full_path_.clear();
        nav_active_ = false;
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Waypoint[%zu] reached", current_step_index_);

    auto &dp = full_path_[current_step_index_];
    int action = dp.action;

    if (is_specific_action(action)) {
        trigger_action(action);
    } else if (action == to_act(ActionCode::SLEEP_90S)) {
        RCLCPP_INFO(this->get_logger(),
            "Action SLEEP_90S: sleeping 90s at waypoint[%zu]", current_step_index_);
        publish_vis_control(make_stop_vc());
        publish_state(interfaces_vis::msg::MapperState::IDLE);

        sleep_timer_ = this->create_wall_timer(
            std::chrono::seconds(90),
            std::bind(&MapperVision::on_sleep_done, this));
    } else if (action == to_act(ActionCode::MOVE_Z_UP) ||
               action == to_act(ActionCode::MOVE_Z_DOWN)) {
        // 矫正阶段回调已处理完毕: fine_done 时已清零 move_z 并重置 waiting 状态
        if (!waiting_for_move_z_) {
            RCLCPP_INFO(this->get_logger(),
                "Action %d: phase callbacks handled move_z, advancing", action);
            current_step_index_++;
            process_next_waypoint();
            return;
        }
        // 降级: 矫正阶段事件未收到 (旧版 navigation_control 或 simple_movement),
        // 使用 300ms 盲等作为 fallback
        publish_vis_control(make_default_vc());
        RCLCPP_WARN(this->get_logger(),
            "Action %d: no phase events, fallback 300ms hold then clear", action);
        move_z_hold_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(300),
            [this]() {
                move_z_hold_timer_->cancel();
                move_z_hold_timer_.reset();
                waiting_for_move_z_ = false;
                auto vc_clear = make_default_vc();
                vc_clear.move_z = 0;
                publish_vis_control(vc_clear);
                current_step_index_++;
                process_next_waypoint();
            });
    } else {
        // action=0 路过点,直接推进
        current_step_index_++;
        process_next_waypoint();
    }
}

bool MapperVision::is_specific_action(int action) const
{
    return (action == to_act(ActionCode::GRIPPER_UP) ||
            action == to_act(ActionCode::GRIPPER_DOWN) ||
            action == to_act(ActionCode::GRAB_400_BLOCK) ||
            action == to_act(ActionCode::GRAB_UP) ||
            action == to_act(ActionCode::GRAB_DOWN) ||
            action == to_act(ActionCode::PAUSE_WAIT) ||
            action == to_act(ActionCode::GRAB_WEAPON) ||
            action == to_act(ActionCode::RELEASE_BLOCK) ||
            action == to_act(ActionCode::CONNECT_R1) ||
            action == to_act(ActionCode::CLIMB_R1));
}

// ================================================================
// Ack 机制: trigger_action → waiting_for_ack_ → on_action_success
//
//   mapper 到达目标点
//        ↓
//   trigger_action(): 发 STOP + 特定 arm_action, waiting_for_ack_=true
//        ↓
//   STM32 收到命令, 执行机械臂动作
//        ↓
//   动作完成 → /control_callback (action_success=1)
//        ↓ (waiting_for_ack_=true 才响应, 防止旧 ack 误触发)
//   on_action_success(): GRAB_UP/DOWN 设 move_z, 其他清零
//        ↓
//   current_step_index_++, process_next_waypoint() (下一个路点)
// ================================================================

void MapperVision::trigger_action(int action)
{
    // 等待新 ack: 重置上升沿检测器, 避免 bridge 只转发 1 导致 prev 永远是 1
    prev_action_success_ = 0;

    // STOP 通道 + 保持 move_z/arm_action (防止冲零)
    auto vc = make_stop_vc();

    // 根据 action 类型覆写 arm_action
    switch (static_cast<ActionCode>(action)) {
    case ActionCode::GRIPPER_UP:   vc.arm_action = to_arm(ArmAction::GRIP_UP_200); break;
    case ActionCode::GRIPPER_DOWN:  vc.arm_action = to_arm(ArmAction::GRIP_DOWN_200); break;
    case ActionCode::GRAB_400_BLOCK: vc.arm_action = to_arm(ArmAction::GRAB_400); break;
    case ActionCode::GRAB_UP:       vc.arm_action = to_arm(ArmAction::GRIP_UP_200); break;
    case ActionCode::GRAB_DOWN:     vc.arm_action = to_arm(ArmAction::GRIP_DOWN_200); break;
    case ActionCode::PAUSE_WAIT:    break;
    case ActionCode::GRAB_WEAPON:   vc.arm_action = to_arm(ArmAction::GRAB_WEAPON); break;
    case ActionCode::RELEASE_BLOCK: vc.arm_action = to_arm(ArmAction::RELEASE_BLOCK); break;
    case ActionCode::CONNECT_R1:    vc.connect_r1 = true; break;
    case ActionCode::CLIMB_R1:      vc.climb_r1 = true; break;
    default:
        RCLCPP_WARN(this->get_logger(), "trigger_action: unsupported action=%d", action);
        return;
    }

    publish_vis_control(vc);
    publish_state(interfaces_vis::msg::MapperState::CONTROLLED);
    waiting_for_ack_ = true;
    RCLCPP_INFO(this->get_logger(), "Action %d: trigger published (CONTROLLED, waiting_for_ack)", action);
}

void MapperVision::on_sleep_done()
{
    sleep_timer_->cancel();
    sleep_timer_.reset();
    RCLCPP_INFO(this->get_logger(), "Action SLEEP_90S: sleep done, advancing from waypoint[%zu]",
                current_step_index_);
    current_step_index_++;
    process_next_waypoint();
}

// ================================================================
// MOVE_Z 矫正阶段精准控制
//
// 问题: MOVE_Z_UP/DOWN 需要在矫正特定阶段发 move_z, 不能太早也不能太晚.
//       太早: 机器人还没到位, 机械臂就动了;
//       太晚: 机器人已经到位, move_z 清零时还没发出来.
//
// 方案: 订阅 /navigation/correction_phase (navigation_control 在矫正各阶段发布)
//
// 流程:
//   process_next_waypoint() → waiting_for_move_z_=true, pending_move_z_=UP/DOWN
//        ↓                    cross_step_ = (next.height != cur.height)
//   navigation_control 矫正:
//        phase1 (转朝向) → phase2 (前移) → [coarse_done] → phase3 (精校yaw) → [fine_done]
//                                                   ↓                           ↓
//                                        cross_step_=true:              同台阶:清零 move_z
//                                        发 pending_move_z_             跨台阶:保持
//                                        (机械臂提前开始动作,
//                                         精校期间同时进行)
//
//   注意: fine_done 时通道用 nav_mode_ 决定, 不能用硬编码 SIMPLE.
//        fine_done 可能因 DDS 跨 topic 乱序在 process_next_waypoint() 之后才到达,
//        若发 SIMPLE 会覆盖掉 NAV2.
// ================================================================

void MapperVision::correction_phase_callback(const std_msgs::msg::String::SharedPtr msg)
{
    if (!waiting_for_move_z_) return;

    if (msg->data == "coarse_done" && cross_step_) {
        // 跨台阶: 粗校完成 → 位置已近, 发 move_z 让机械臂开始动作
        auto vc = interfaces_vis::msg::VisControl();
        vc.cmd_vel_channel = to_chan(CmdVelChannel::SIMPLE);  // 保持矫正通道, 不切回 NAV2
        vc.move_z = pending_move_z_;
        publish_vis_control(vc);
        RCLCPP_INFO(this->get_logger(),
            "CORRECTION coarse_done (cross_step): move_z=%d", pending_move_z_);
    } else if (msg->data == "fine_done") {
        waiting_for_move_z_ = false;
        // move_z 清零不再由精矫完成触发, 改为由 STM32 action_success=1 统一归零
        if (!cross_step_) {
            RCLCPP_INFO(this->get_logger(),
                "CORRECTION fine_done (same_step): done (move_z cleared by STM32 ack)");
        } else {
            // 跨台阶: fine_done 不清零, move_z 延续到后续 waypoint
            RCLCPP_INFO(this->get_logger(),
                "CORRECTION fine_done (cross_step): keep move_z=%d", effective_move_z_);
        }
    }
}

void MapperVision::on_action_success(int8_t v)
{
    // bridge 已做 0→1 上升沿过滤, mapper 用 waiting_for_ack_ 门控
    // 不重复做上升沿检测, 否则连续两次 success 的第二次会被丢弃
    prev_action_success_ = v;

    if (v != 1) {
        RCLCPP_DEBUG(this->get_logger(), "action_success=%d ignored (v!=1)", v);
        return;
    }

    // ================================================================
    // 外部触发: STM32 报告动作完成 (action_success 0→1) → 归零 move_z
    //
    // 确保机械动作完成后 move_z 被硬件侧清零.
    // 替代原先 correction_phase_callback fine_done 的软件侧清零.
    //
    // 注意: 如果 move_z 已经是 0, 跳过发布以避免 cmd_vel_channel 被误切.
    // ================================================================
    if (effective_move_z_ != 0) {
        auto vc = make_default_vc();
        vc.move_z = 0;
        publish_vis_control(vc);
        RCLCPP_INFO(this->get_logger(), "action_success=1: move_z → 0");
    }

    // ================================================================
    // Ack 机制: 仅在 waiting_for_ack 时推进路点
    // ================================================================
    if (!nav_active_) {
        RCLCPP_DEBUG(this->get_logger(),
            "action_success=1 ack skipped (nav not active)");
        return;
    }

    if (!waiting_for_ack_) {
        RCLCPP_DEBUG(this->get_logger(),
            "action_success=1 ack skipped (not waiting)");
        return;
    }

    if (current_step_index_ >= full_path_.size()) {
        RCLCPP_WARN(this->get_logger(),
            "action_success=1 received but current_step_index_=%zu >= full_path_size=%zu",
            current_step_index_, full_path_.size());
        waiting_for_ack_ = false;
        return;
    }

    waiting_for_ack_ = false;

    auto &dp = full_path_[current_step_index_];
    int action = dp.action;
    RCLCPP_INFO(this->get_logger(),
        "action_success=1 accepted (action=%d), advancing", action);

    // CLIMB_R1: 直接推进
    if (action == to_act(ActionCode::CLIMB_R1)) {
        publish_state(interfaces_vis::msg::MapperState::MAPPING);
        current_step_index_++;
        process_next_waypoint();
        return;
    }

    // GRAB_WEAPON: 保持 arm_action (不冲零)
    if (action == to_act(ActionCode::GRAB_WEAPON)) {
        auto vc = make_default_vc();
        vc.arm_action = to_arm(ArmAction::GRAB_WEAPON);
        publish_vis_control(vc);
    }

    publish_state(interfaces_vis::msg::MapperState::MAPPING);

    // GRAB_UP / GRAB_DOWN: 300ms 延迟让 bridge 转发 move_z=0 后再推进
    bool need_hold = (action == to_act(ActionCode::GRAB_UP) ||
                      action == to_act(ActionCode::GRAB_DOWN));
    if (need_hold) {
        move_z_hold_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(300),
            [this]() {
                move_z_hold_timer_->cancel();
                move_z_hold_timer_.reset();
                current_step_index_++;
                process_next_waypoint();
            });
    } else {
        current_step_index_++;
        process_next_waypoint();
    }
}

void MapperVision::publish_state(int8_t s)
{
    auto msg = interfaces_vis::msg::MapperState();
    msg.state = s;
    mapper_state_pub_->publish(msg);
}

// ============================================================
// YAML
// ============================================================

void MapperVision::load_yaml_config()
{
    try {
        std::string yaml_path = this->get_parameter("mapper_yaml_path").as_string();
        if (yaml_path.empty()) {
            yaml_path = wuer_config::config_path("mapper_vision.yaml");
            RCLCPP_INFO(this->get_logger(), "mapper_yaml_path not set, using default: %s", yaml_path.c_str());
        }

        YAML::Node config = YAML::LoadFile(yaml_path);
        auto root = config["mapper_vision"];

        if (root["map_area1"] && root["map_area1"].IsSequence() &&
            root["map_area1"].size() == 6) {
            for (int i = 0; i < 6; i++)
                map_area1_[i] = static_cast<int8_t>(root["map_area1"][i].as<int>());
            RCLCPP_INFO(this->get_logger(), "Loaded map_area1 from YAML");
        }

        if (root["map_area2"] && root["map_area2"].IsSequence() &&
            root["map_area2"].size() == 12) {
            for (int i = 0; i < 12; i++)
                map_area2_[i] = static_cast<int8_t>(root["map_area2"][i].as<int>());
            RCLCPP_INFO(this->get_logger(), "Loaded map_area2 from YAML");
        }

        if (root["map_area3"] && root["map_area3"].IsSequence() &&
            root["map_area3"].size() == 9) {
            for (int i = 0; i < 9; i++)
                map_area3_[i] = static_cast<int8_t>(root["map_area3"][i].as<int>());
            RCLCPP_INFO(this->get_logger(), "Loaded map_area3 from YAML");
        }

        if (root["is_red"]) {
            bool is_red = root["is_red"].as<bool>();
            RCLCPP_INFO(this->get_logger(), "Loaded is_red=%s from YAML (map only, param unchanged)",
                        is_red ? "RED" : "BLUE");
        }
        if (root["nav_mode"]) {
            nav_mode_ = root["nav_mode"].as<int>();
            RCLCPP_INFO(this->get_logger(), "Loaded nav_mode=%d from YAML", nav_mode_);
        }
    } catch (const std::exception &e) {
        RCLCPP_WARN(this->get_logger(),
            "Failed to load YAML config: %s, using default zeros", e.what());
    }
}

// ============================================================
// /mapper/set_map
// ============================================================

void MapperVision::set_map_callback(
    const interfaces_vis::srv::SetMap::Request::SharedPtr request,
    interfaces_vis::srv::SetMap::Response::SharedPtr response)
{
    if (request->map_area == 1) {
        if (request->index < 0 || request->index >= 6) {
            response->success = 0;
            RCLCPP_WARN(this->get_logger(), "SetMap area1 invalid index=%d", request->index);
            return;
        }
        map_area1_[request->index] = request->value;
        response->success = 1;
        replan_area1();
    } else if (request->map_area == 2) {
        if (request->index < 0 || request->index >= 12) {
            response->success = 0;
            RCLCPP_WARN(this->get_logger(), "SetMap area2 invalid index=%d", request->index);
            return;
        }
        if (nav_active_) {
            response->success = 0;
            RCLCPP_WARN(this->get_logger(), "SetMap area2 rejected: nav active");
            return;
        }
        map_area2_[request->index] = request->value;
        response->success = 1;
        replan_area2();
    } else if (request->map_area == 3) {
        if (request->index < 0 || request->index >= 9) {
            response->success = 0;
            RCLCPP_WARN(this->get_logger(), "SetMap area3 invalid index=%d", request->index);
            return;
        }
        map_area3_[request->index] = request->value;
        response->success = 1;
        replan_area3();
    } else {
        response->success = 0;
        RCLCPP_WARN(this->get_logger(), "SetMap invalid map_area=%d", request->map_area);
    }
}

void MapperVision::replan_area1()
{
    auto msg = interfaces_vis::msg::MapArea1();
    msg.is_red = this->get_parameter("is_red").as_bool();
    for (int i = 0; i < 6; i++) msg.map[i] = map_area1_[i];
    map_area1_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Re-plan area1");
}

void MapperVision::replan_area2()
{
    auto msg = interfaces_vis::msg::MapArea2();
    msg.is_red = this->get_parameter("is_red").as_bool();
    for (int i = 0; i < 12; i++) msg.map[i] = map_area2_[i];
    map_area2_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Re-plan area2");
}

void MapperVision::replan_area3()
{
    auto msg = interfaces_vis::msg::MapArea3();
    msg.is_red = this->get_parameter("is_red").as_bool();
    for (int i = 0; i < 9; i++) msg.map[i] = map_area3_[i];
    map_area3_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Re-plan area3");
}

void MapperVision::action_done_callback(
    const interfaces_vis::srv::ActionDone::Request::SharedPtr request,
    interfaces_vis::srv::ActionDone::Response::SharedPtr response)
{
    RCLCPP_INFO(this->get_logger(),
        "Manual action_done: action_success=%d", request->action_success);

    on_action_success(request->action_success);
    response->success = true;
}

void MapperVision::trigger_action_callback(
    const interfaces_vis::srv::TriggerAction::Request::SharedPtr request,
    interfaces_vis::srv::TriggerAction::Response::SharedPtr response)
{
    if (nav_active_ && current_step_index_ < full_path_.size()) {
        trigger_action(request->action_code);
        response->success = true;
        response->message = "action triggered";
        RCLCPP_INFO(this->get_logger(),
            "TriggerAction service: action_code=%d", request->action_code);
    } else {
        response->success = false;
        response->message = "nav not active or out of range";
        RCLCPP_WARN(this->get_logger(),
            "TriggerAction service rejected: nav_active=%d step=%zu/%zu",
            nav_active_, current_step_index_, full_path_.size());
    }
}

void MapperVision::skip_waypoint_callback(
    const interfaces_vis::srv::SkipWaypoint::Request::SharedPtr,
    interfaces_vis::srv::SkipWaypoint::Response::SharedPtr response)
{
    if (!nav_active_ || full_path_.empty()) {
        response->success = false;
        response->message = "no active navigation";
        RCLCPP_WARN(this->get_logger(), "SkipWaypoint: no active nav");
        return;
    }

    publish_vis_control(make_stop_vc());

    // 等 ack 阶段: 直接模拟 ack 推进, 不走 navigation_control
    if (waiting_for_ack_) {
        RCLCPP_INFO(this->get_logger(), "SkipWaypoint: firing synthetic ack for action");
        on_action_success(1);  // 模拟 STM32 回报, 推进路点
        response->success = true;
        response->message = "skipped waiting_for_ack, advanced";
        return;
    }

    // 导航进行中: 委托 navigation_control 跳过当前阶段
    if (!nav_skip_cli_->wait_for_service(std::chrono::seconds(1))) {
        response->success = false;
        response->message = "navigation_control not available";
        RCLCPP_WARN(this->get_logger(), "SkipWaypoint: nav_skip service unavailable");
        return;
    }

    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    nav_skip_cli_->async_send_request(req,
        [this, response](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            auto result = future.get();
            response->success = result->success;
            response->message = result->message;
            RCLCPP_INFO(this->get_logger(), "SkipWaypoint: %s", result->message.c_str());
        });

    response->success = true;
    response->message = "skip sent to navigation_control";
}

void MapperVision::cancel_nav_callback(
    const interfaces_vis::srv::CancelNav::Request::SharedPtr,
    interfaces_vis::srv::CancelNav::Response::SharedPtr response)
{
    full_path_.clear();
    nav_active_ = false;
    waiting_for_ack_ = false;

    publish_vis_control(make_stop_vc());

    response->success = true;
    response->message = "navigation cancelled";
    RCLCPP_WARN(this->get_logger(), "CancelNav service: nav cancelled, channel=STOP");
}

void MapperVision::publish_waypoints()
{
    interfaces_vis::msg::WaypointList msg;
    for (const auto &dp : full_path_) {
        interfaces_vis::msg::Pose2D p;
        p.x = dp.rel_x / 1000.0;
        p.y = dp.rel_y / 1000.0;
        p.yaw = dp.rel_yaw;
        msg.waypoints.push_back(p);
    }
    waypoint_list_pub_->publish(msg);
}

}  // namespace mapper_vision

RCLCPP_COMPONENTS_REGISTER_NODE(mapper_vision::MapperVision)
