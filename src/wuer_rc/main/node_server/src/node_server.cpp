#include "wuer_config/paths.hpp"
#include "node_server/node_server.hpp"

#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_resource.hpp>

#include <unistd.h>
#include <sys/wait.h>
#include <dlfcn.h>
#include <cstring>
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <filesystem>

namespace node_server
{

// ============================================================
// 构造 / 析构
// ============================================================

NodeServer::NodeServer(const rclcpp::NodeOptions &options)
    : Node("node_server", options)
{
    plugin_executor_ =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(), 2);

    node_state_pub_ = this->create_publisher<interfaces_vis::msg::NodeStateList>(
        "/node_server/state", 10);

    manage_srv_ = this->create_service<interfaces_vis::srv::NodeServer>(
        "/manage_node",
        std::bind(&NodeServer::manage_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    this->declare_parameter<int>("health_check_interval_ms", 2000);
    this->declare_parameter<std::string>("yaml_config_path", wuer_config::config_path("init_node.yaml"));

    rebuild_health_timer();

    param_callback_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params)
        -> rcl_interfaces::msg::SetParametersResult
        {
            for (const auto &p : params) {
                if (p.get_name() == "health_check_interval_ms") {
                    int ms = p.as_int();
                    if (ms < 100) {
                        RCLCPP_WARN(this->get_logger(),
                            "health_check_interval_ms too small (%d), clamping to 100ms", ms);
                        ms = 100;
                    }
                    rebuild_health_timer();
                    RCLCPP_INFO(this->get_logger(),
                        "Health check interval updated to %d ms", ms);
                }
            }
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            return result;
        });

    RCLCPP_INFO(this->get_logger(), "node_server ready");

    int n = init();
    RCLCPP_INFO(this->get_logger(), "init: %d nodes started", n);
}

NodeServer::~NodeServer()
{
    std::vector<std::string> keys;
    for (const auto &[key, mn] : nodes_) {
        if (mn.status == RUNNING)
            keys.push_back(key);
    }
    for (const auto &key : keys) {
        auto it = nodes_.find(key);
        if (it == nodes_.end()) continue;
        if (it->second.as_plugin)
            stop_plugin(it->second.package, it->second.node);
        else
            stop_normal(it->second.package, it->second.node);
    }

    if (plugin_thread_ && plugin_thread_->joinable()) {
        plugin_executor_->cancel();
        plugin_thread_->join();
    }
}

// ============================================================
// 初始化
// ============================================================

int NodeServer::init()
{
    std::string yaml_path = this->get_parameter("yaml_config_path").as_string();
    if (yaml_path.empty()) {
        RCLCPP_ERROR(this->get_logger(), "yaml_config_path not set, cannot init");
        return 1;
    }

    YAML::Node config;
    try {
        config = YAML::LoadFile(yaml_path);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to load %s: %s", yaml_path.c_str(), e.what());
        return 0;
    }

    auto root = config["node_server"];
    if (!root || !root["groups"]) {
        RCLCPP_ERROR(this->get_logger(),
            "init_node.yaml: missing 'node_server/groups'");
        return 0;
    }

    // 解析所有组定义
    for (const auto &grp : root["groups"]) {
        std::string gname = grp.first.as<std::string>();
        std::vector<NodeDef> defs;
        for (const auto &entry : grp.second) {
            NodeDef nd;
            nd.pkg = entry["package"].as<std::string>();

            // launch_file 与 node 字段二选一
            if (entry["launch_file"]) {
                nd.node      = entry["launch_file"].as<std::string>();
                nd.is_launch = true;
                nd.plugin    = false;
            } else {
                nd.node      = entry["node"].as<std::string>();
                nd.is_launch = false;
                nd.plugin    = entry["plugin"].as<bool>(false);
            }
            defs.push_back(nd);
        }
        groups_[gname] = defs;
        RCLCPP_INFO(this->get_logger(),
            "group '%s': %zu entries", gname.c_str(), defs.size());
    }

    // 启动 init_groups 指定的组
    int started = 0;
    if (root["init_groups"] && root["init_groups"].IsSequence()) {
        for (const auto &g : root["init_groups"]) {
            std::string gname = g.as<std::string>();
            int n = start_group(gname);
            if (n > 0) started += n;
        }
    }

    RCLCPP_INFO(this->get_logger(),
        "init complete: %d nodes started across %zu groups",
        started, root["init_groups"] ? root["init_groups"].size() : 0);

    publish_node_state();
    return started;
}

// ============================================================
// 组操作
// ============================================================

int NodeServer::start_group(const std::string &group_name)
{
    auto it = groups_.find(group_name);
    if (it == groups_.end()) {
        RCLCPP_WARN(this->get_logger(),
            "Group '%s' not defined", group_name.c_str());
        return -1;
    }

    int started = 0;
    int already_on = 0;
    for (const auto &nd : it->second) {
        std::string key = make_key(nd.pkg, nd.node);
        auto nit = nodes_.find(key);
        if (nit != nodes_.end() && nit->second.status == RUNNING) {
            already_on++;
            continue;
        }

        bool ok;
        if (nd.is_launch) {
            ok = start_launch(nd.pkg, nd.node);
        } else if (nd.plugin) {
            ok = start_plugin(nd.pkg, nd.node);
        } else {
            ok = start_normal(nd.pkg, nd.node);
        }

        if (ok) {
            started++;
            RCLCPP_INFO(this->get_logger(),
                "group '%s': started %s/%s", group_name.c_str(),
                nd.pkg.c_str(), nd.node.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(),
                "group '%s': SKIP %s/%s (failed)",
                group_name.c_str(), nd.pkg.c_str(), nd.node.c_str());
        }
    }

    RCLCPP_INFO(this->get_logger(),
        "group '%s': %d started, %d already on / %zu total", group_name.c_str(),
        started, already_on, it->second.size());
    return started + already_on;
}

int NodeServer::stop_group(const std::string &group_name)
{
    auto it = groups_.find(group_name);
    if (it == groups_.end()) {
        RCLCPP_WARN(this->get_logger(),
            "Group '%s' not defined", group_name.c_str());
        return -1;
    }

    int stopped = 0;
    int already_off = 0;
    for (const auto &nd : it->second) {
        std::string key = make_key(nd.pkg, nd.node);
        auto nit = nodes_.find(key);
        if (nit == nodes_.end() || nit->second.status != RUNNING) {
            already_off++;
            continue;
        }

        bool ok;
        if (nd.is_launch) {
            ok = stop_launch(nd.pkg, nd.node);
        } else if (nd.plugin) {
            ok = stop_plugin(nd.pkg, nd.node);
        } else {
            ok = stop_normal(nd.pkg, nd.node);
        }

        if (ok) {
            stopped++;
        }
    }

    RCLCPP_INFO(this->get_logger(),
        "group '%s': %d stopped, %d already off / %zu total", group_name.c_str(),
        stopped, already_off, it->second.size());
    return stopped + already_off;
}

// ============================================================
// 服务回调
// ============================================================

void NodeServer::manage_callback(
    const interfaces_vis::srv::NodeServer::Request::SharedPtr req,
    interfaces_vis::srv::NodeServer::Response::SharedPtr res)
{
    // action=3: 全局紧急重启
    if (req->action == 3) {
        RCLCPP_WARN(this->get_logger(), "EMERGENCY RESTART ALL");
        res->success = emergency_restart_all();
        return;
    }

    // action=4: 启动一组 (n>=0 算成功: 0=已全启, >0=启了一些)
    if (req->action == 4) {
        int n = start_group(req->package_name);
        res->success = (n >= 0);
        return;
    }

    // action=5: 停止一组 (n>=0 算成功: 0=已全停, >0=停了一些)
    if (req->action == 5) {
        int n = stop_group(req->package_name);
        res->success = (n >= 0);
        return;
    }

    RCLCPP_INFO(this->get_logger(),
        "manage_node: action=%d pkg=%s node=%s plugin=%d",
        req->action, req->package_name.c_str(),
        req->node_name.c_str(), req->as_plugin);

    bool ok = false;
    if (req->as_plugin) {
        switch (req->action) {
        case 0: ok = start_plugin(req->package_name, req->node_name); break;
        case 1: ok = stop_plugin(req->package_name, req->node_name); break;
        case 2: ok = query_plugin(req->package_name, req->node_name); break;
        default:
            RCLCPP_WARN(this->get_logger(), "Unknown action=%d", req->action);
            break;
        }
    } else {
        switch (req->action) {
        case 0: ok = start_normal(req->package_name, req->node_name); break;
        case 1: ok = stop_normal(req->package_name, req->node_name); break;
        case 2: ok = query_normal(req->package_name, req->node_name); break;
        default:
            RCLCPP_WARN(this->get_logger(), "Unknown action=%d", req->action);
            break;
        }
    }
    res->success = ok;
}

// ============================================================
// 发布节点状态
// ============================================================

void NodeServer::publish_node_state()
{
    interfaces_vis::msg::NodeStateList msg;
    for (const auto &[key, mn] : nodes_) {
        interfaces_vis::msg::NodeState ns;
        ns.package   = mn.package;
        ns.node      = mn.node;
        ns.as_plugin = mn.as_plugin;
        ns.status    = static_cast<int8_t>(mn.status);
        msg.nodes.push_back(ns);
    }
    node_state_pub_->publish(msg);
}

// ============================================================
// 健康检查
// ============================================================

void NodeServer::rebuild_health_timer()
{
    health_timer_.reset();

    int interval_ms = 2000;
    if (this->has_parameter("health_check_interval_ms"))
        interval_ms = this->get_parameter("health_check_interval_ms").as_int();

    health_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(interval_ms),
        std::bind(&NodeServer::check_health, this));
}

void NodeServer::check_health()
{
    std::vector<std::string> dead_keys;
    std::vector<std::string> dead_launches;
    for (auto &[key, mn] : nodes_) {
        if (mn.status != RUNNING) continue;

        bool alive = false;
        if (mn.as_plugin) {
            alive = (mn.wrapper.get_node_base_interface() != nullptr);
        } else {
            alive = (kill(mn.pid, 0) == 0);
        }

        if (!alive) {
            if (mn.is_launch) {
                // launch 死了不自动重启 (避免循环 spawn 窗口),
                // 反而要清掉它可能遗留的子进程组孤儿
                RCLCPP_ERROR(this->get_logger(),
                    "Launch %s died unexpectedly — killing surviving children,NOT auto-restart",
                    key.c_str());
                int status;
                waitpid(mn.pid, &status, WNOHANG);
                killpg(mn.pid, SIGKILL);
                dead_launches.push_back(key);
            } else {
                RCLCPP_ERROR(this->get_logger(),
                    "Node %s died unexpectedly, auto-restarting...", key.c_str());
                if (!mn.as_plugin) {
                    int status;
                    waitpid(mn.pid, &status, WNOHANG);
                }
                dead_keys.push_back(key);
            }
        }
    }

    // launch 死了的从 nodes_ 移除,不重启 (main_node 状态机决定后续)
    for (const auto &key : dead_launches) {
        nodes_.erase(key);
    }
    if (!dead_launches.empty()) {
        publish_node_state();
    }

    for (const auto &key : dead_keys) {
        auto it = nodes_.find(key);
        if (it == nodes_.end()) continue;

        ManagedNode mn = it->second;
        nodes_.erase(it);

        bool ok = false;
        if (mn.is_launch) {
            ok = start_launch(mn.package, mn.node);
        } else if (mn.as_plugin) {
            ok = start_plugin(mn.package, mn.node);
        } else {
            ok = start_normal(mn.package, mn.node);
        }

        if (ok) {
            RCLCPP_INFO(this->get_logger(),
                "Node %s auto-restarted successfully", key.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(),
                "Node %s auto-restart FAILED", key.c_str());
        }
    }
}

// ============================================================
// 普通进程模式
// ============================================================

bool NodeServer::start_normal(const std::string &pkg, const std::string &node)
{
    std::string key = make_key(pkg, node);
    auto it = nodes_.find(key);
    if (it != nodes_.end() && it->second.status == RUNNING) {
        RCLCPP_WARN(this->get_logger(),
            "Node %s already running", key.c_str());
        return false;
    }

    std::string exe = find_executable(pkg, node);
    if (exe.empty()) {
        RCLCPP_ERROR(this->get_logger(),
            "Executable not found: %s/%s", pkg.c_str(), node.c_str());
        return false;
    }

    pid_t pid = fork();
    if (pid < 0) {
        RCLCPP_ERROR(this->get_logger(), "fork failed: %s", strerror(errno));
        return false;
    }

    if (pid == 0) {
        // 走 ros2 run 而非直接 execlp 二进制, 确保 DDS 发现正常
        execlp("ros2", "ros2", "run", pkg.c_str(), node.c_str(), "--ros-args",
               "-r", (std::string("__node:=") + node).c_str(),
               nullptr);
        _exit(1);
    }

    ManagedNode mn;
    mn.package   = pkg;
    mn.node      = node;
    mn.as_plugin = false;
    mn.is_launch = false;
    mn.status    = RUNNING;
    mn.pid       = pid;
    nodes_[key]  = mn;

    RCLCPP_INFO(this->get_logger(),
        "Started normal node %s (pid=%d)", key.c_str(), pid);
    publish_node_state();
    return true;
}

bool NodeServer::stop_normal(const std::string &pkg, const std::string &node)
{
    std::string key = make_key(pkg, node);
    auto it = nodes_.find(key);
    if (it == nodes_.end() || it->second.status != RUNNING) {
        RCLCPP_WARN(this->get_logger(),
            "Node %s not running", key.c_str());
        return false;
    }

    pid_t pid = it->second.pid;

    if (kill(pid, SIGTERM) != 0) {
        RCLCPP_ERROR(this->get_logger(),
            "kill(SIGTERM) pid=%d failed: %s", pid, strerror(errno));
    }

    int status;
    int wait_ret = waitpid(pid, &status, WNOHANG);
    for (int i = 0; i < 30 && wait_ret == 0; i++) {
        usleep(100000);
        wait_ret = waitpid(pid, &status, WNOHANG);
    }

    if (wait_ret == 0) {
        RCLCPP_WARN(this->get_logger(),
            "Node %s didn't stop gracefully, sending SIGKILL", key.c_str());
        kill(pid, SIGKILL);
        waitpid(pid, &status, 0);
    }

    nodes_.erase(it);
    RCLCPP_INFO(this->get_logger(),
        "Stopped normal node %s", key.c_str());
    publish_node_state();
    return true;
}

// ============================================================
// ros2 launch 模式
// ============================================================

bool NodeServer::start_launch(const std::string &pkg, const std::string &launch_file)
{
    std::string key = make_key(pkg, launch_file);
    auto it = nodes_.find(key);
    if (it != nodes_.end() && it->second.status == RUNNING) {
        RCLCPP_WARN(this->get_logger(), "Launch %s already running", key.c_str());
        return false;
    }

    pid_t pid = fork();
    if (pid < 0) {
        RCLCPP_ERROR(this->get_logger(), "fork failed: %s", strerror(errno));
        return false;
    }

    if (pid == 0) {
        // 子进程: 新建一个进程组,让 stop_launch 可以一次性 killpg 整个 launch 子树
        setpgid(0, 0);
        execlp("ros2", "ros2", "launch", pkg.c_str(), launch_file.c_str(), nullptr);
        _exit(1);
    }

    // 父进程一并 setpgid 防 race(子进程可能还没执行到 setpgid)
    setpgid(pid, pid);

    ManagedNode mn;
    mn.package    = pkg;
    mn.node       = launch_file;
    mn.as_plugin  = false;
    mn.is_launch  = true;
    mn.status     = RUNNING;
    mn.pid        = pid;
    nodes_[key]   = mn;

    RCLCPP_INFO(this->get_logger(),
        "Started launch %s (pgid=%d)", key.c_str(), pid);
    publish_node_state();
    return true;
}

bool NodeServer::stop_launch(const std::string &pkg, const std::string &launch_file)
{
    std::string key = make_key(pkg, launch_file);
    auto it = nodes_.find(key);
    if (it == nodes_.end() || it->second.status != RUNNING) {
        RCLCPP_WARN(this->get_logger(), "Launch %s not running", key.c_str());
        return false;
    }

    pid_t pgid = it->second.pid;

    if (killpg(pgid, SIGINT) != 0) {
        RCLCPP_WARN(this->get_logger(),
            "killpg(SIGINT) pgid=%d failed: %s", pgid, strerror(errno));
    }

    int status;
    int wait_ret = 0;
    for (int i = 0; i < 50 && wait_ret == 0; i++) {
        wait_ret = waitpid(pgid, &status, WNOHANG);
        if (wait_ret != 0) break;
        usleep(100000);
    }

    if (wait_ret == 0) {
        RCLCPP_WARN(this->get_logger(),
            "Launch %s didn't stop after SIGINT, sending SIGKILL to group", key.c_str());
        killpg(pgid, SIGKILL);
        waitpid(pgid, &status, 0);
    }

    nodes_.erase(it);
    RCLCPP_INFO(this->get_logger(), "Stopped launch %s", key.c_str());
    publish_node_state();
    return true;
}

bool NodeServer::query_normal(const std::string &pkg, const std::string &node)
{
    std::string key = make_key(pkg, node);
    auto it = nodes_.find(key);
    if (it == nodes_.end()) {
        RCLCPP_DEBUG(this->get_logger(),
            "Node %s not managed", key.c_str());
        return false;
    }

    if (kill(it->second.pid, 0) == 0) {
        RCLCPP_DEBUG(this->get_logger(),
            "Node %s is running (pid=%d)", key.c_str(), it->second.pid);
        return true;
    } else {
        it->second.status = ERROR;
        RCLCPP_WARN(this->get_logger(),
            "Node %s pid=%d not alive", key.c_str(), it->second.pid);
        return false;
    }
}

// ============================================================
// 插件模式
// ============================================================

bool NodeServer::start_plugin(const std::string &pkg, const std::string &plugin_class)
{
    std::string key = make_key(pkg, plugin_class);
    auto it = nodes_.find(key);
    if (it != nodes_.end() && it->second.status == RUNNING) {
        RCLCPP_WARN(this->get_logger(),
            "Plugin %s already loaded", key.c_str());
        return false;
    }

    std::string lib_path = find_component_library(pkg, plugin_class);
    if (lib_path.empty()) {
        RCLCPP_ERROR(this->get_logger(),
            "Component library not found for %s/%s",
            pkg.c_str(), plugin_class.c_str());
        return false;
    }

    // Get or create ClassLoader from cache (per official ComponentManager pattern:
    // one ClassLoader per .so path, never unload until process exit)
    std::shared_ptr<class_loader::ClassLoader> loader;
    auto cache_it = loader_cache_.find(lib_path);
    if (cache_it != loader_cache_.end()) {
        loader = cache_it->second;
    } else {
        try {
            loader = std::make_shared<class_loader::ClassLoader>(lib_path);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(),
                "ClassLoader(%s) failed: %s", lib_path.c_str(), e.what());
            return false;
        }
        loader_cache_[lib_path] = loader;
    }

    rclcpp_components::NodeInstanceWrapper wrapper;
    if (!create_component_instance(loader, plugin_class, wrapper)) {
        RCLCPP_ERROR(this->get_logger(),
            "Failed to create component instance %s from %s",
            plugin_class.c_str(), lib_path.c_str());
        return false;
    }

    auto node_base = wrapper.get_node_base_interface();
    if (!node_base) {
        RCLCPP_ERROR(this->get_logger(),
            "Plugin %s wrapper returned null node_base", plugin_class.c_str());
        return false;
    }

    plugin_executor_->add_node(node_base);

    // 如果 spin 线程不存在或已退出 (所有插件节点曾被清空导致 spin() 返回),
    // 则重新创建, 否则插件加入 executor 后无人驱动, 节点看似 RUNNING 实际不工作.
    if (!plugin_thread_ || !plugin_thread_->joinable()) {
        if (plugin_thread_ && !plugin_thread_->joinable()) {
            plugin_thread_->join();  // 回收已退出的旧线程
        }
        plugin_thread_ = std::make_unique<std::thread>([this]() {
            try {
                plugin_executor_->spin();
            } catch (const std::exception &e) {
                RCLCPP_FATAL(this->get_logger(),
                    "plugin_executor CRASHED with std::exception: %s", e.what());
            } catch (...) {
                RCLCPP_FATAL(this->get_logger(),
                    "plugin_executor CRASHED with unknown exception");
            }
        });
    }

    ManagedNode mn;
    mn.package    = pkg;
    mn.node       = plugin_class;
    mn.as_plugin  = true;
    mn.is_launch  = false;
    mn.status     = RUNNING;
    mn.pid        = 0;
    mn.lib_path   = lib_path;
    mn.wrapper    = wrapper;
    nodes_[key]   = mn;

    RCLCPP_INFO(this->get_logger(),
        "Loaded plugin %s", key.c_str());
    publish_node_state();
    return true;
}

bool NodeServer::stop_plugin(const std::string &pkg, const std::string &plugin_class)
{
    std::string key = make_key(pkg, plugin_class);
    auto it = nodes_.find(key);
    if (it == nodes_.end() || it->second.status != RUNNING) {
        RCLCPP_WARN(this->get_logger(),
            "Plugin %s not loaded", key.c_str());
        return false;
    }

    auto &mn = it->second;

    try {
        auto node_base = mn.wrapper.get_node_base_interface();
        if (node_base) {
            plugin_executor_->remove_node(node_base);
        }
        mn.wrapper = rclcpp_components::NodeInstanceWrapper();
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(),
            "Exception while stopping plugin %s: %s", key.c_str(), e.what());
        mn.status = ERROR;
        return false;
    }

    nodes_.erase(it);

    RCLCPP_INFO(this->get_logger(),
        "Unloaded plugin %s", key.c_str());
    publish_node_state();
    return true;
}

bool NodeServer::query_plugin(const std::string &pkg, const std::string &plugin_class)
{
    std::string key = make_key(pkg, plugin_class);
    auto it = nodes_.find(key);
    bool running = (it != nodes_.end() &&
                    it->second.status == RUNNING &&
                    it->second.wrapper.get_node_base_interface() != nullptr);

    RCLCPP_DEBUG(this->get_logger(),
        "Plugin %s: %s", key.c_str(), running ? "running" : "stopped");
    return running;
}

// ============================================================
// 全局紧急重启
// ============================================================

bool NodeServer::emergency_restart_all()
{
    std::vector<ManagedNode> to_restart;
    for (auto &[key, mn] : nodes_) {
        if (mn.status == RUNNING || mn.status == ERROR) {
            to_restart.push_back(mn);
        }
    }

    if (to_restart.empty()) {
        RCLCPP_WARN(this->get_logger(), "No managed nodes to restart");
        return false;
    }

    for (auto &[key, mn] : nodes_) {
        if (mn.as_plugin) {
            auto node_base = mn.wrapper.get_node_base_interface();
            if (node_base) plugin_executor_->remove_node(node_base);
            mn.wrapper = rclcpp_components::NodeInstanceWrapper();
            // ClassLoader 保留在 loader_cache_ 中, 不销毁
        } else {
            kill(mn.pid, SIGKILL);
            int status;
            waitpid(mn.pid, &status, 0);
        }
    }
    nodes_.clear();

    bool any_restarted = false;
    for (const auto &mn : to_restart) {
        RCLCPP_WARN(this->get_logger(),
            "Emergency restart: %s/%s", mn.package.c_str(), mn.node.c_str());

        bool ok = false;
        if (mn.as_plugin) {
            ok = start_plugin(mn.package, mn.node);
        } else {
            ok = start_normal(mn.package, mn.node);
        }

        if (ok) {
            any_restarted = true;
            RCLCPP_INFO(this->get_logger(),
                "Emergency restart %s/%s: OK", mn.package.c_str(), mn.node.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(),
                "Emergency restart %s/%s: FAILED", mn.package.c_str(), mn.node.c_str());
        }
    }

    publish_node_state();
    return any_restarted;
}

// ============================================================
// 工具函数
// ============================================================

std::string NodeServer::make_key(const std::string &pkg, const std::string &node)
{
    return pkg + "/" + node;
}

std::string NodeServer::find_executable(const std::string &pkg, const std::string &node)
{
    try {
        std::string prefix = ament_index_cpp::get_package_prefix(pkg);
        std::string exe = prefix + "/lib/" + pkg + "/" + node;

        if (std::filesystem::exists(exe)) {
            return exe;
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(),
            "Package %s not found: %s", pkg.c_str(), e.what());
    }
    return "";
}

std::string NodeServer::find_component_library(const std::string &pkg, const std::string &plugin_class)
{
    // ament_index 资源文件 rclcpp_components/<pkg> 每行: "ClassName;lib/libxxx.so"
    try {
        std::string content;
        std::string prefix;
        if (ament_index_cpp::get_resource("rclcpp_components", pkg, content, &prefix)) {
            std::stringstream ss(content);
            std::string line;
            while (std::getline(ss, line)) {
                if (line.empty()) continue;
                auto sep = line.find(';');
                if (sep == std::string::npos) continue;
                std::string cls = line.substr(0, sep);
                std::string rel = line.substr(sep + 1);
                if (cls == plugin_class) {
                    return prefix + "/" + rel;
                }
            }
            RCLCPP_WARN(this->get_logger(),
                "Class '%s' not in resource index of pkg '%s', falling back to name search",
                plugin_class.c_str(), pkg.c_str());
        }
    } catch (const std::exception &e) {
        RCLCPP_WARN(this->get_logger(),
            "ament_index lookup failed for %s: %s", pkg.c_str(), e.what());
    }

    // 兜底: lib<pkg>_component.so 或目录里第一个 *component*.so
    try {
        std::string prefix = ament_index_cpp::get_package_prefix(pkg);
        std::string lib_path = prefix + "/lib/lib" + pkg + "_component.so";
        if (std::filesystem::exists(lib_path)) return lib_path;

        std::string lib_dir = prefix + "/lib/";
        for (const auto &entry : std::filesystem::directory_iterator(lib_dir)) {
            if (entry.path().extension() == ".so") {
                std::string name = entry.path().filename().string();
                if (name.find("component") != std::string::npos) {
                    return entry.path().string();
                }
            }
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(),
            "Fallback library search failed for %s: %s", pkg.c_str(), e.what());
    }

    return "";
}

bool NodeServer::create_component_instance(
    std::shared_ptr<class_loader::ClassLoader> loader,
    const std::string &plugin_class,
    rclcpp_components::NodeInstanceWrapper &out_wrapper)
{
    // class_loader 注册名是模板包装形式 "rclcpp_components::NodeFactoryTemplate<X>"
    std::string wrapped_name =
        "rclcpp_components::NodeFactoryTemplate<" + plugin_class + ">";

    auto available = loader->getAvailableClasses<rclcpp_components::NodeFactory>();
    bool found = false;
    for (const auto &c : available) {
        if (c == wrapped_name) { found = true; break; }
    }
    if (!found) {
        std::string list;
        for (const auto &c : available) list += "\n  - " + c;
        RCLCPP_ERROR(this->get_logger(),
            "Class '%s' not registered in ClassLoader. Looking for '%s'. Available:%s",
            plugin_class.c_str(), wrapped_name.c_str(), list.c_str());
        return false;
    }

    try {
        auto factory = loader->createUniqueInstance<rclcpp_components::NodeFactory>(wrapped_name);
        rclcpp::NodeOptions opts;
        out_wrapper = factory->create_node_instance(opts);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(),
            "createInstance(%s) failed: %s", wrapped_name.c_str(), e.what());
        return false;
    }

    if (!out_wrapper.get_node_base_interface()) {
        RCLCPP_ERROR(this->get_logger(),
            "Wrapper for %s has null node_base_interface", plugin_class.c_str());
        return false;
    }

    return true;
}

}  // namespace node_server

RCLCPP_COMPONENTS_REGISTER_NODE(node_server::NodeServer)
