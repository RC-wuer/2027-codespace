#ifndef MAPPER_VISION_MAPPER_VISION_HPP
#define MAPPER_VISION_MAPPER_VISION_HPP

#include <rclcpp/rclcpp.hpp>
#include <interfaces_vis/msg/map_area1.hpp>
#include <interfaces_vis/msg/map_area2.hpp>
#include <interfaces_vis/msg/map_area3.hpp>
#include <interfaces_vis/msg/detail_points_msg.hpp>
#include <interfaces_vis/msg/vis_control.hpp>
#include <interfaces_vis/msg/control_callback.hpp>
#include <interfaces_vis/msg/mapper_state.hpp>
#include <interfaces_vis/srv/set_map.hpp>
#include <interfaces_vis/srv/start_nav.hpp>
#include <interfaces_vis/srv/navigate_waypoint.hpp>
#include <interfaces_vis/srv/action_done.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <interfaces_vis/srv/trigger_action.hpp>
#include <interfaces_vis/srv/cancel_nav.hpp>
#include <interfaces_vis/srv/skip_waypoint.hpp>
#include <interfaces_vis/srv/node_server.hpp>
#include <interfaces_vis/msg/pose2_d.hpp>
#include <interfaces_vis/msg/waypoint_list.hpp>
#include <std_msgs/msg/string.hpp>

#include <vector>
#include <map>
#include <string>
#include <memory>

namespace mapper_vision
{

/**
 * @brief 导航中央调度器
 *
 * 职责:
 *   1. 接收 /map → 转发给子规划器 (mapper_area1/2/3, mapper_main)
 *   2. 收集 6 段 detail_path → stitch 为 full_path_
 *   3. 异步逐个执行路点: 调 navigation_control → 等结果 → 触发动作 → 推进
 *
 * 关键状态机:
 *   - ack 机制: trigger_action → waiting_for_ack_ → on_action_success → 推进
 *   - MOVE_Z 时机: 监听 /navigation/correction_phase, 在粗/精校完成时精准控制 move_z
 *   - VisControl 保持: effective_move_z_ / effective_arm_action_ 防止被后续帧冲零
 */
class MapperVision : public rclcpp::Node
{
public:
    explicit MapperVision(const rclcpp::NodeOptions &options);

private:
    // ================================================================
    // SECTION 1 — 路径段数据结构
    // ================================================================

    /// 一段路径在 full_path_ 中的起止位置
    struct SegBound { size_t start; size_t count; };

    // 6 段独立路径 (由 6 个子规划器分别发布)
    std::vector<interfaces_vis::msg::DetailPoints> path_area1_;
    std::vector<interfaces_vis::msg::DetailPoints> path_a1_to_a2_;
    std::vector<interfaces_vis::msg::DetailPoints> path_area2_;
    std::vector<interfaces_vis::msg::DetailPoints> path_a2_to_a3_;
    std::vector<interfaces_vis::msg::DetailPoints> path_area3_;
    std::vector<interfaces_vis::msg::DetailPoints> path_a3_to_finish_;

    /// 拼合后的完整执行路径
    std::vector<interfaces_vis::msg::DetailPoints> full_path_;

    /// 各段在 full_path_ 中的边界 (用于按 area 启动导航)
    std::map<std::string, SegBound> seg_bounds_;

    // ================================================================
    // SECTION 2 — 地图缓存 & 导航模式
    // ================================================================

    int8_t map_area1_[6] = {};
    int8_t map_area2_[12] = {};
    int8_t map_area3_[9] = {};

    int nav_mode_ = 1;        ///< NavMode: 0=simple_movement, 1=nav2

    // ================================================================
    // SECTION 3 — 路径执行状态
    // ================================================================

    bool nav_active_ = false;         ///< 导航进行中
    size_t current_step_index_ = 0;   ///< full_path_ 中的当前位置
    int current_nav_area_ = 0;        ///< 当前导航区域 (nav2 超时时用于重新规划)

    // ================================================================
    // SECTION 4 — Ack 机制 (STM32 动作完成确认)
    //
    // 流程:
    //   trigger_action() → 发 arm_action + STOP, waiting_for_ack_=true
    //   STM32 执行完成 → /control_callback (action_success=1)
    //   on_action_success() → 仅在 waiting_for_ack_=true 时响应 → 推进
    //
    // 设计要点: waiting_for_ack_ 防止 STM32 持续上报旧 ack 导致误推进
    // ================================================================

    int8_t prev_action_success_ = 0;    ///< 上升沿检测: 前一帧的 action_success
    bool waiting_for_ack_ = false;

    // ================================================================
    // SECTION 5 — MOVE_Z 矫正阶段精准控制
    //
    // 问题: MOVE_Z_UP/DOWN 的 move_z 需要在矫正期间精准发 (不能太早也不能太晚)
    // 方案: 订阅 /navigation/correction_phase, 在 coarse_done/fine_done 时精准发送
    //
    // 流程:
    //   process_next_waypoint() → waiting_for_move_z_=true, pending_move_z_=UP/DOWN
    //   navigation_control 矫正:
    //     phase1 → phase2 → [coarse_done] → phase3 → [fine_done]
    //                              ↓                        ↓
    //                   cross_step_?                   同台阶: 清零
    //                   是: 发 move_z (机械臂提前动作)    跨台阶: 保持
    //
    // cross_step_ 判断: 下一个路点的 height != 当前路点 height
    // ================================================================

    bool waiting_for_move_z_ = false;   ///< 在等矫正阶段事件
    int8_t pending_move_z_ = 0;         ///< 等待发送的 move_z (1=UP, 2=DOWN, 0=清零)
    bool cross_step_ = false;           ///< 是否跨台阶 (决定在 coarse_done 还是 fine_done 发)

    // ================================================================
    // SECTION 6 — VisControl 状态保持 (防冲零)
    //
    // 问题: navigation_control 矫正期间也发 VisControl, 若 mapper_vision
    //       在推进时发一帧不带 move_z/arm_action 的 VisControl, 会冲掉
    //       之前设好的值。
    //
    // 方案: publish_vis_control() 自动记录最近有效的 move_z/arm_action,
    //       后续帧用 effective_* 填充, 不会发 0 覆盖。
    // ================================================================

    int8_t effective_channel_ = 0;      ///< 最近有效的 cmd_vel_channel
    int8_t effective_move_z_ = 0;       ///< 最近有效的 move_z
    int8_t effective_arm_action_ = 0;   ///< 最近有效的 arm_action

    /// 发 VisControl 并更新 effective_* 状态 (唯一的 VisControl 出口)
    void publish_vis_control(const interfaces_vis::msg::VisControl &vc) {
        effective_channel_ = vc.cmd_vel_channel;
        effective_move_z_ = vc.move_z;
        effective_arm_action_ = vc.arm_action;
        vis_control_pub_->publish(vc);
    }

    // ================================================================
    // SECTION 7 — Timer
    // ================================================================

    rclcpp::TimerBase::SharedPtr initial_replan_timer_;  ///< 启动 2s 后首次 replan
    rclcpp::TimerBase::SharedPtr sleep_timer_;            ///< SLEEP_90S 定时器
    rclcpp::TimerBase::SharedPtr move_z_hold_timer_;     ///< move_z 300ms 保持 (ack 后 / 降级)

    // ================================================================
    // SECTION 8 — ROS2 通信接口
    // ================================================================

    // -- Publisher --
    rclcpp::Publisher<interfaces_vis::msg::MapArea1>::SharedPtr map_area1_pub_;
    rclcpp::Publisher<interfaces_vis::msg::MapArea2>::SharedPtr map_area2_pub_;
    rclcpp::Publisher<interfaces_vis::msg::MapArea3>::SharedPtr map_area3_pub_;
    rclcpp::Publisher<interfaces_vis::msg::VisControl>::SharedPtr vis_control_pub_;
    rclcpp::Publisher<interfaces_vis::msg::MapperState>::SharedPtr mapper_state_pub_;
    rclcpp::Publisher<interfaces_vis::msg::WaypointList>::SharedPtr waypoint_list_pub_;

    // -- Subscription --
    rclcpp::Subscription<interfaces_vis::msg::MapArea2>::SharedPtr map_sub_;
    rclcpp::Subscription<interfaces_vis::msg::ControlCallback>::SharedPtr control_callback_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_area1_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_area2_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_area3_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_a1_to_a2_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_a2_to_a3_sub_;
    rclcpp::Subscription<interfaces_vis::msg::DetailPointsMSG>::SharedPtr detail_path_a3_to_finish_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr correction_phase_sub_;

    // -- Service Server --
    rclcpp::Service<interfaces_vis::srv::SetMap>::SharedPtr set_map_srv_;
    rclcpp::Service<interfaces_vis::srv::StartNav>::SharedPtr start_nav_srv_;
    rclcpp::Service<interfaces_vis::srv::ActionDone>::SharedPtr action_done_srv_;
    rclcpp::Service<interfaces_vis::srv::TriggerAction>::SharedPtr trigger_action_srv_;
    rclcpp::Service<interfaces_vis::srv::CancelNav>::SharedPtr cancel_nav_srv_;
    rclcpp::Service<interfaces_vis::srv::SkipWaypoint>::SharedPtr skip_waypoint_srv_;

    // -- Service Client --
    rclcpp::Client<interfaces_vis::srv::NavigateWaypoint>::SharedPtr nav_wp_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav_skip_cli_;
    rclcpp::Client<interfaces_vis::srv::NodeServer>::SharedPtr manage_node_cli_;

    // ================================================================
    // SECTION 9 — VisControl 辅助构造函数 (减少重复代码)
    // ================================================================

    /// 构造默认 VisControl (NAV2/SIMPLE + effective_move_z + effective_arm_action)
    interfaces_vis::msg::VisControl make_default_vc() const;

    /// 构造 STOP VisControl (cmd_vel_channel=STOP + 保持 move_z/arm_action)
    interfaces_vis::msg::VisControl make_stop_vc() const;

    // ================================================================
    // SECTION 10 — 回调 & 服务处理 (实现见 .cpp)
    // ================================================================

    // -- /map 转发 --
    void map_callback(const interfaces_vis::msg::MapArea2::SharedPtr msg);

    // -- detail_path 订阅 (6 个) --
    void detail_path_area1_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);
    void detail_path_area2_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);
    void detail_path_area3_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);
    void detail_path_a1_to_a2_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);
    void detail_path_a2_to_a3_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);
    void detail_path_a3_to_finish_callback(const interfaces_vis::msg::DetailPointsMSG::SharedPtr msg);

    // -- 路径执行 --
    void process_next_waypoint();
    void on_waypoint_done(
        rclcpp::Client<interfaces_vis::srv::NavigateWaypoint>::SharedFuture future);

    // -- 动作 & ack --
    bool is_specific_action(int action) const;
    void trigger_action(int action);
    void on_action_success(int8_t arm_action);
    void on_sleep_done();

    // -- 矫正阶段 --
    void correction_phase_callback(const std_msgs::msg::String::SharedPtr msg);

    // -- Service --
    void start_nav_callback(
        const interfaces_vis::srv::StartNav::Request::SharedPtr request,
        interfaces_vis::srv::StartNav::Response::SharedPtr response);
    void set_map_callback(
        const interfaces_vis::srv::SetMap::Request::SharedPtr request,
        interfaces_vis::srv::SetMap::Response::SharedPtr response);
    void action_done_callback(
        const interfaces_vis::srv::ActionDone::Request::SharedPtr request,
        interfaces_vis::srv::ActionDone::Response::SharedPtr response);
    void trigger_action_callback(
        const interfaces_vis::srv::TriggerAction::Request::SharedPtr request,
        interfaces_vis::srv::TriggerAction::Response::SharedPtr response);
    void cancel_nav_callback(
        const interfaces_vis::srv::CancelNav::Request::SharedPtr request,
        interfaces_vis::srv::CancelNav::Response::SharedPtr response);
    void skip_waypoint_callback(
        const interfaces_vis::srv::SkipWaypoint::Request::SharedPtr request,
        interfaces_vis::srv::SkipWaypoint::Response::SharedPtr response);

    // -- replan --
    void replan_area1();
    void replan_area2();
    void replan_area3();

    // -- 工具 --
    void stitch_paths();
    void load_yaml_config();
    void publish_state(int8_t s);
    void publish_waypoints();
    void ensure_vision_running();

    // -- 参数回调 --
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    bool vision_pre_triggered_ = false;
};

}  // namespace mapper_vision

#endif
