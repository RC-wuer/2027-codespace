#include <rclcpp/rclcpp.hpp>
#include "node_server/node_server.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions opts;
    auto node = std::make_shared<node_server::NodeServer>(opts);

    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);

    try {
        exec.spin();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(node->get_logger(),
            "node_server main executor CRASHED with std::exception: %s", e.what());
    } catch (...) {
        RCLCPP_FATAL(node->get_logger(),
            "node_server main executor CRASHED with unknown exception");
    }

    rclcpp::shutdown();
    return 0;
}
