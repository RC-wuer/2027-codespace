#ifndef NODE_SERVER_NODE_SERVER_HPP
#define NODE_SERVER_NODE_SERVER_HPP

#include <rclcpp/rclcpp.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <interfaces_vis/srv/node_server.hpp>
#include <interfaces_vis/msg/node_state_list.hpp>

#include <map>
#include <string>
#include <memory>
#include <vector>
#include <unordered_map>
#include <csignal>

namespace node_server
{

/**
 * @class NodeServer
 * @brief 节点生命周期管理器 (独立 ROS 节点)
 *
 * 提供 /manage_node 服务, 任何节点可呼叫来操作其他节点.
 * 通过 /node_server/state 发布当前节点清单供 MainNode 状态机使用.
 */
class NodeServer : public rclcpp::Node
{
public:
    /// 节点状态
    enum Status : int8_t {
        STOPPED  = 0,
        RUNNING  = 1,
        STARTING = 2,
        STOPPING = 3,
        ERROR    = 4,
    };

    explicit NodeServer(const rclcpp::NodeOptions &options);
    ~NodeServer() override;

private:
    // ============================================================
    // 被管理节点信息
    // ============================================================
    struct ManagedNode {
        std::string package;
        std::string node;
        bool as_plugin;
        bool is_launch;          // true 时 node 字段存的是 launch_file 名
        Status status;
        pid_t pid;               // launch 时是 process group leader pid
        // 插件加载相关 (as_plugin=true 时使用)
        std::string lib_path;    // .so 路径, ClassLoader 由 loader_cache_ 统一管理
        rclcpp_components::NodeInstanceWrapper wrapper;
    };

    /// 节点注册表, key = "package/node"
    std::map<std::string, ManagedNode> nodes_;

    /// 组定义, key = 组名, value = 节点清单
    struct NodeDef {
        std::string pkg;
        std::string node;        // is_launch=true 时,这里存 launch_file
        bool plugin;
        bool is_launch;
    };
    std::map<std::string, std::vector<NodeDef>> groups_;

    /// 插件节点专用 executor (独立线程)
    rclcpp::executors::MultiThreadedExecutor::SharedPtr plugin_executor_;
    std::unique_ptr<std::thread> plugin_thread_;

    /// ClassLoader 缓存 (key=lib_path): stop 时不卸载 .so, 避免 dlclose/dlopen 循环导致 segfault
    std::unordered_map<std::string, std::shared_ptr<class_loader::ClassLoader>> loader_cache_;

    /// 健康检查定时器
    rclcpp::TimerBase::SharedPtr health_timer_;

    /// 参数变更回调句柄
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    /// 发布当前节点清单
    rclcpp::Publisher<interfaces_vis::msg::NodeStateList>::SharedPtr node_state_pub_;

    /// /manage_node 服务
    rclcpp::Service<interfaces_vis::srv::NodeServer>::SharedPtr manage_srv_;

    // ============================================================
    // 初始化
    // ============================================================

    int init();

    int start_group(const std::string &group_name);
    int stop_group(const std::string &group_name);

    // ============================================================
    // 服务回调
    // ============================================================

    void manage_callback(
        const interfaces_vis::srv::NodeServer::Request::SharedPtr req,
        interfaces_vis::srv::NodeServer::Response::SharedPtr res);

    // ============================================================
    // 发布
    // ============================================================

    void publish_node_state();

    // ============================================================
    // 健康检查
    // ============================================================

    void rebuild_health_timer();
    void check_health();

    // ============================================================
    // 普通进程模式 (fork/exec)
    // ============================================================

    bool start_normal(const std::string &pkg, const std::string &node);
    bool stop_normal(const std::string &pkg, const std::string &node);
    bool query_normal(const std::string &pkg, const std::string &node);

    // ============================================================
    // ros2 launch 模式 (fork + execlp ros2 launch <pkg> <launch_file>)
    // ============================================================

    bool start_launch(const std::string &pkg, const std::string &launch_file);
    bool stop_launch(const std::string &pkg, const std::string &launch_file);

    // ============================================================
    // 插件模式 (组件加载)
    // ============================================================

    bool start_plugin(const std::string &pkg, const std::string &plugin_class);
    bool stop_plugin(const std::string &pkg, const std::string &plugin_class);
    bool query_plugin(const std::string &pkg, const std::string &plugin_class);

    // ============================================================
    // 工具
    // ============================================================

    bool emergency_restart_all();

    static std::string make_key(const std::string &pkg, const std::string &node);

    std::string find_executable(const std::string &pkg, const std::string &node);

    std::string find_component_library(const std::string &pkg, const std::string &node);

    /// 从已有 ClassLoader 创建组件实例 (不负责 dlopen, 由 start_plugin 缓存管理)
    bool create_component_instance(
        std::shared_ptr<class_loader::ClassLoader> loader,
        const std::string &plugin_class,
        rclcpp_components::NodeInstanceWrapper &out_wrapper);
};

}  // namespace node_server

#endif  // NODE_SERVER_NODE_SERVER_HPP
