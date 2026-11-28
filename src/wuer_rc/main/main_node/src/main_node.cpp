#include "wuer_config/paths.hpp"
/**
 * @file main_node.cpp
 * @brief 主状态机节点
 *
 * 状态: STARTING / MAPPING / CONTROLLED / RESTARTED
 *
 * 触发器:
 *   - 启动 → STARTING (初始)
 *   - /mapper/state = MAPPING    → state = MAPPING
 *   - /mapper/state = CONTROLLED → state = CONTROLLED
 *   - /mapper/state = FINISHED   → state = STARTING (并清空 temp_map.yaml)
 *
 * 行为(每次状态切换):
 *   - 调 /light/set: STARTING=1, MAPPING=2, CONTROLLED=3, RESTARTED=4
 *   - 进 STARTING 同时调 /manage_node action=4 group=external 起 4 个 launch
 *   - 进 STARTING 检查 temp_map.yaml,文件存在且 size>0 算"残留"
 *   - main_node 自身不发 /main/stop_control(那是急停开关,不与状态机联动)
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <interfaces_vis/srv/node_server.hpp>
#include <interfaces_vis/srv/error_handle.hpp>
#include <interfaces_vis/srv/set_light.hpp>
#include <interfaces_vis/msg/node_state_list.hpp>
#include <interfaces_vis/msg/mapper_state.hpp>
#include <interfaces_vis/msg/stop_control.hpp>
#include <interfaces_vis/msg/from_stm32.hpp>
#include <interfaces_vis/shared_constants.hpp>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

namespace main_node
{

using namespace std::chrono_literals;

class MainNode : public rclcpp::Node
{
public:
    explicit MainNode(const rclcpp::NodeOptions &options)
        : Node("main_node", options)
    {
        this->declare_parameter<std::string>("temp_map_path", wuer_config::runtime_path("temp_map.yaml"));
        this->declare_parameter<std::string>("external_group", "external");
        this->declare_parameter<double>("external_grace_sec", 5.0);
        temp_map_path_   = this->get_parameter("temp_map_path").as_string();
        external_group_  = this->get_parameter("external_group").as_string();
        grace_sec_       = this->get_parameter("external_grace_sec").as_double();

        // 订阅
        mapper_state_sub_ = this->create_subscription<interfaces_vis::msg::MapperState>(
            "/mapper/state",
            rclcpp::QoS(10).reliable().transient_local(),
            std::bind(&MainNode::on_mapper_state, this, std::placeholders::_1));

        from_stm32_sub_ = this->create_subscription<interfaces_vis::msg::FromSTM32>(
            "/stm32", 10,
            std::bind(&MainNode::on_from_stm32, this, std::placeholders::_1));

        node_state_sub_ = this->create_subscription<interfaces_vis::msg::NodeStateList>(
            "/node_server/state", 10,
            std::bind(&MainNode::on_node_state, this, std::placeholders::_1));

        // 发布 / 服务客户端 / 服务端
        stop_control_pub_ = this->create_publisher<interfaces_vis::msg::StopControl>(
            interfaces_vis::constants::topic::MAIN_STOP_CONTROL, 10);

        manage_client_ = this->create_client<interfaces_vis::srv::NodeServer>(
            interfaces_vis::constants::service::MANAGE_NODE);
        light_client_  = this->create_client<interfaces_vis::srv::SetLight>(
            interfaces_vis::constants::service::LIGHT_SET);

        error_srv_ = this->create_service<interfaces_vis::srv::ErrorHandle>(
            interfaces_vis::constants::service::ERROR_HANDLE,
            std::bind(&MainNode::on_error, this,
                      std::placeholders::_1, std::placeholders::_2));

        // 初始: 发一次 stop_control=false (急停未触发)
        publish_stop(false);

        // 进 STARTING
        enter_starting();

        // 周期 ready-check (仅在 STARTING 内有用,其它状态自动 no-op)
        ready_timer_ = this->create_wall_timer(
            500ms, std::bind(&MainNode::ready_check, this));

        RCLCPP_INFO(this->get_logger(), "main_node ready (state=STARTING)");
    }

private:
    enum class State : int8_t { STARTING = 0, MAPPING = 1, CONTROLLED = 2, RESTARTED = 3 };

    static constexpr int8_t COLOR_STARTING  = 1;
    static constexpr int8_t COLOR_MAPPING   = 2;
    static constexpr int8_t COLOR_CONTROLLED = 3;
    static constexpr int8_t COLOR_RESTARTED = 4;

    static const char *state_name(State s) {
        switch (s) {
        case State::STARTING:   return "STARTING";
        case State::MAPPING:    return "MAPPING";
        case State::CONTROLLED: return "CONTROLLED";
        case State::RESTARTED:  return "RESTARTED";
        }
        return "?";
    }

    // ============================================================
    // 状态转移
    // ============================================================

    void enter_starting()
    {
        bool first_time = !external_launched_;
        state_ = State::STARTING;
        RCLCPP_INFO(this->get_logger(), "→ STARTING (first_time=%d)", first_time);
        set_light(COLOR_STARTING);

        if (first_time) {
            start_external_group();
            external_launched_ = true;
            external_started_time_ = this->now();
        }
        // ready_check 接管轮询: 一旦 ready 就什么都不做(等 mapper 发 state)
    }

    void enter_mapping()
    {
        state_ = State::MAPPING;
        RCLCPP_INFO(this->get_logger(), "→ MAPPING");
        set_light(COLOR_MAPPING);
    }

    void enter_controlled()
    {
        state_ = State::CONTROLLED;
        RCLCPP_INFO(this->get_logger(), "→ CONTROLLED");
        // light 基础色设 3;mapper 同时把 cmd_vel_channel 切到 2,
        // light 插件检测到 stop_active 会自动覆盖显示为 8
        set_light(COLOR_CONTROLLED);
    }

    void enter_restarted()
    {
        state_ = State::RESTARTED;
        RCLCPP_WARN(this->get_logger(),
            "→ RESTARTED (residual temp_map detected, recovery TODO)");
        set_light(COLOR_RESTARTED);
    }

    void finish_to_starting()
    {
        RCLCPP_INFO(this->get_logger(), "mapper FINISHED → cleanup + STARTING");
        clear_temp_map();
        // 不重启 4 个 launch
        state_ = State::STARTING;
        set_light(COLOR_STARTING);
    }

    // ============================================================
    // 回调
    // ============================================================

    void on_mapper_state(const interfaces_vis::msg::MapperState::SharedPtr msg)
    {
        int8_t s = msg->state;
        RCLCPP_INFO(this->get_logger(),
            "mapper/state=%d (current main state=%s)", s, state_name(state_));

        switch (s) {
        case interfaces_vis::msg::MapperState::MAPPING:
            enter_mapping();
            break;
        case interfaces_vis::msg::MapperState::CONTROLLED:
            enter_controlled();
            break;
        case interfaces_vis::msg::MapperState::FINISHED:
            finish_to_starting();
            break;
        case interfaces_vis::msg::MapperState::IDLE:
            // mapper 自己空闲,不改 main state
            break;
        default:
            break;
        }
    }

    void on_from_stm32(const interfaces_vis::msg::FromSTM32::SharedPtr)
    {
        stm32_seen_ = true;
    }

    void on_node_state(const interfaces_vis::msg::NodeStateList::SharedPtr msg)
    {
        node_snapshot_.clear();
        for (const auto &ns : msg->nodes) {
            node_snapshot_[ns.package + "/" + ns.node] = ns;
        }
    }

    void on_error(
        const interfaces_vis::srv::ErrorHandle::Request::SharedPtr req,
        interfaces_vis::srv::ErrorHandle::Response::SharedPtr res)
    {
        RCLCPP_ERROR(this->get_logger(),
            "Error report: node=%d code=%d", req->error_node, req->error_code);
        res->success = true;
    }

    // ============================================================
    // ready-check (仅 STARTING 状态)
    // ============================================================

    bool check_light_ready()  { return light_client_->service_is_ready(); }
    bool check_bridge_ready() {
        return this->count_publishers(interfaces_vis::constants::topic::BRIDGE_STM32) > 0;
    }
    bool check_stm32_ready()  { return stm32_seen_; }

    void ready_check()
    {
        if (state_ != State::STARTING) return;
        if (ready_done_) return;

        // 5 秒 grace: 等 external launch 起来再开始 check
        if (external_launched_) {
            auto elapsed = (this->now() - external_started_time_).seconds();
            if (elapsed < grace_sec_) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "ready_check: waiting for external grace (%.1f/%.1f s)",
                    elapsed, grace_sec_);
                return;
            }
        }

        bool light  = check_light_ready();
        bool bridge = check_bridge_ready();
        bool stm32  = check_stm32_ready();

        RCLCPP_INFO(this->get_logger(),
            "ready_check: light=%d bridge=%d stm32=%d", light, bridge, stm32);

        if (!(light && bridge && stm32)) {
            return;  // 下一个 500ms 再试
        }

        ready_done_ = true;
        RCLCPP_INFO(this->get_logger(), "ready_check: ALL READY");

        // 设灯 STARTING 颜色
        set_light(COLOR_STARTING);

        // 检查 temp_map 残留
        if (has_residual_temp_map()) {
            enter_restarted();
        }
        // 否则保持 STARTING,等 mapper 触发
    }

    // ============================================================
    // temp_map 操作
    // ============================================================

    bool has_residual_temp_map() const
    {
        std::error_code ec;
        if (!std::filesystem::exists(temp_map_path_, ec)) return false;
        auto sz = std::filesystem::file_size(temp_map_path_, ec);
        if (ec) return false;
        return sz > 0;
    }

    void clear_temp_map()
    {
        // 保留空文件 (不删)
        std::ofstream f(temp_map_path_, std::ios::trunc);
        if (!f.is_open()) {
            RCLCPP_WARN(this->get_logger(),
                "clear_temp_map: cannot open %s", temp_map_path_.c_str());
            return;
        }
        f.close();
        RCLCPP_INFO(this->get_logger(),
            "temp_map cleared (kept as empty file): %s", temp_map_path_.c_str());
    }

    // ============================================================
    // 外部 launch 组启动
    // ============================================================

    void start_external_group()
    {
        if (!manage_client_->wait_for_service(2s)) {
            RCLCPP_ERROR(this->get_logger(),
                "/manage_node not available, cannot start external launches");
            return;
        }

        auto req = std::make_shared<interfaces_vis::srv::NodeServer::Request>();
        req->action       = 4;  // start_group
        req->package_name = external_group_;
        req->node_name    = "";
        req->as_plugin    = false;

        manage_client_->async_send_request(
            req,
            [this](rclcpp::Client<interfaces_vis::srv::NodeServer>::SharedFuture f) {
                bool ok = f.get()->success;
                RCLCPP_INFO(this->get_logger(),
                    "start_group(%s) → %s", external_group_.c_str(),
                    ok ? "OK" : "FAILED");
            });
    }

    // ============================================================
    // light service 调用
    // ============================================================

    void set_light(int8_t color)
    {
        if (!light_client_->service_is_ready()) {
            // 还没起来时静默
            RCLCPP_DEBUG(this->get_logger(),
                "set_light(%d): light service not ready", color);
            return;
        }
        auto req = std::make_shared<interfaces_vis::srv::SetLight::Request>();
        req->light_color = color;
        light_client_->async_send_request(req,
            [this, color](rclcpp::Client<interfaces_vis::srv::SetLight>::SharedFuture f) {
                bool ok = f.get()->success;
                RCLCPP_INFO(this->get_logger(),
                    "set_light(%d) → %s", color, ok ? "OK" : "FAILED");
            });
    }

    // ============================================================
    // stop_control 发布(急停,目前只在构造时发一次 false)
    // ============================================================

    void publish_stop(bool stop)
    {
        auto msg = interfaces_vis::msg::StopControl();
        msg.stop = stop;
        stop_control_pub_->publish(msg);
    }

    // ============================================================
    // 成员
    // ============================================================

    State state_ = State::STARTING;
    bool external_launched_ = false;
    bool ready_done_ = false;
    std::atomic<bool> stm32_seen_{false};
    rclcpp::Time external_started_time_;
    double grace_sec_ = 5.0;
    std::string temp_map_path_;
    std::string external_group_;

    std::map<std::string, interfaces_vis::msg::NodeState> node_snapshot_;

    rclcpp::Subscription<interfaces_vis::msg::MapperState>::SharedPtr mapper_state_sub_;
    rclcpp::Subscription<interfaces_vis::msg::FromSTM32>::SharedPtr from_stm32_sub_;
    rclcpp::Subscription<interfaces_vis::msg::NodeStateList>::SharedPtr node_state_sub_;
    rclcpp::Publisher<interfaces_vis::msg::StopControl>::SharedPtr stop_control_pub_;
    rclcpp::Client<interfaces_vis::srv::NodeServer>::SharedPtr manage_client_;
    rclcpp::Client<interfaces_vis::srv::SetLight>::SharedPtr light_client_;
    rclcpp::Service<interfaces_vis::srv::ErrorHandle>::SharedPtr error_srv_;
    rclcpp::TimerBase::SharedPtr ready_timer_;
};

}  // namespace main_node

RCLCPP_COMPONENTS_REGISTER_NODE(main_node::MainNode)
