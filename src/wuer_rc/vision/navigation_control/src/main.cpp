#include <rclcpp/rclcpp.hpp>
#include "navigation_control/navigation_control.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto node = std::make_shared<navigation_control::NavigationControl>(options);

    // MultiThreadedExecutor lets the service callback block on one thread
    // while action result / timer callbacks fire on another, which is
    // required by the wait-for-finish() pattern inside navigate_callback.
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();

    rclcpp::shutdown();
    return 0;
}
