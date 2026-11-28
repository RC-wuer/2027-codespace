#include "wuer_config/paths.hpp"
#include <rclcpp/rclcpp.hpp>
#include <opencv2/core.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <interfaces_vis/srv/error_handle.hpp>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>
namespace static_tf2
{
    struct CameraPosition
    {
        std::string parent_frame = "base_link";
        std::string child_frame = "camera_link";
        double translation_x = 0.2;
        double translation_y = 0.8;
        double translation_z = 0.5;
        double rotation_x = 0.0;
        double rotation_y = 1.570796327;
        double rotation_z = 0.0;
        void load_from_yaml(const std::string &yaml_file_path)
        {
            cv::FileStorage fs(yaml_file_path, cv::FileStorage::READ);
            if (!fs.isOpened())
            {
                std::cerr << "无法打开YAML文件: " << yaml_file_path << std::endl;
                throw std::runtime_error("无法打开YAML文件");
            }
            cv::FileNode node = fs["static_tf2"];
            if (node.empty())
            {
                std::cerr << "无法加载YAML文件中的static_tf2节点配置: " << yaml_file_path << std::endl;
                fs.release();
                throw std::runtime_error("无法加载YAML文件中的static_tf2节点配置");
            }
            node["parent_frame"] >> parent_frame;
            node["child_frame"] >> child_frame;
            node["translation_x"] >> translation_x;
            node["translation_y"] >> translation_y;
            node["translation_z"] >> translation_z;
            node["roll"] >> rotation_x;
            node["pitch"] >> rotation_y;
            node["yaw"] >> rotation_z;
            fs.release();
        }
    };
    class StaticTF2 : public rclcpp::Node
    {
    public:
        StaticTF2(const rclcpp::NodeOptions &options) : Node("static_tf2_node", options)
        {
             error_handle_client_ = this->create_client<interfaces_vis::srv::ErrorHandle>("/error_handler/error_call");
            this->declare_parameter<std::string>("yaml_file_path", wuer_config::config_path("static_tf2.yaml"));
            std::string yaml_file_path = this->get_parameter("yaml_file_path").as_string();
            try
            {
                cam_position.load_from_yaml(yaml_file_path);
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "YAML文件加载错误: %s", e.what());
                error_reportor(1);
                throw;
            }
            
            // 读取和写入参数
            this->declare_parameter<double>("base_to_cam2k.translation_x", cam_position.translation_x);
            this->declare_parameter<double>("base_to_cam2k.translation_y", cam_position.translation_y);
            this->declare_parameter<double>("base_to_cam2k.translation_z", cam_position.translation_z);
            this->declare_parameter<double>("base_to_cam2k.roll", cam_position.rotation_x);
            this->declare_parameter<double>("base_to_cam2k.pitch", cam_position.rotation_y);
            this->declare_parameter<double>("base_to_cam2k.yaw", cam_position.rotation_z);
            this->declare_parameter<std::string>("base_to_cam2k.child_frame", cam_position.child_frame);
            this->declare_parameter<std::string>("base_to_cam2k.parent_frame", cam_position.parent_frame);
           
            // 构造tf消息
            geometry_msgs::msg::TransformStamped transform_stamped;
            transform_stamped.header.frame_id = cam_position.parent_frame;
            transform_stamped.child_frame_id = cam_position.child_frame;
            transform_stamped.transform.translation.x = cam_position.translation_x;
            transform_stamped.transform.translation.y = cam_position.translation_y;
            transform_stamped.transform.translation.z = cam_position.translation_z;
            transform_stamped.header.stamp = this->get_clock()->now();
            // 四元数转换
            tf2::Quaternion q;
            q.setRPY(cam_position.rotation_x, cam_position.rotation_y, cam_position.rotation_z);
            transform_stamped.transform.rotation.x = q.x();
            transform_stamped.transform.rotation.y = q.y();
            transform_stamped.transform.rotation.z = q.z();
            transform_stamped.transform.rotation.w = q.w();

            static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
            static_broadcaster_->sendTransform(transform_stamped);
            RCLCPP_INFO(this->get_logger(), "[static_tf2_node]从 %s 到 %s 关系已发布！", transform_stamped.header.frame_id.c_str(), transform_stamped.child_frame_id.c_str());
        }

    private:
        int node_number_ = 5;
        rclcpp::Client<interfaces_vis::srv::ErrorHandle>::SharedPtr error_handle_client_;
    
        std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
        CameraPosition cam_position;
        void error_reportor(int error_number)
        {
            if (!error_handle_client_)
            {
                RCLCPP_WARN(get_logger(), "错误处理服务未启动");
                return;
            }
            // 拷贝所需的变量给独立线程，避免依赖 this 指针的生命周期
            auto client = error_handle_client_; // 共享指针，保证 client 存活
            int node_num = node_number_;
            int err_code = error_number;

            // 启动分离线程，不断重试
            std::thread([client, node_num, err_code]()
                        {
        const auto retry_interval = std::chrono::seconds(2); // 重试间隔

        while (rclcpp::ok())
        {
            // 1. 等待服务上线
            if (!client->wait_for_service(retry_interval)) 
            {
                RCLCPP_WARN(rclcpp::get_logger("static_tf2_node"),
                            "错误上报服务仍未就绪，等待 %ld 秒后重试...", retry_interval.count());
                std::this_thread::sleep_for(retry_interval);
                continue;
            }

            // 2. 构造请求
            auto request = std::make_shared<interfaces_vis::srv::ErrorHandle::Request>();
            request->error_node = node_num;
            request->error_code = err_code;

            // 3. 同步等待服务端响应
            auto future = client->async_send_request(request);
            auto result = future.get();   // 会阻塞当前线程直到服务端回复

            // 4. 检查返回结果
            if (result->success) 
            {
                RCLCPP_INFO(rclcpp::get_logger("static_tf2_node"),
                            "错误上报成功 [node=%d, code=%d]",
                            node_num, err_code);
                break;      // 成功，退出重试循环
            } 
            else 
            {
                RCLCPP_WARN(rclcpp::get_logger("static_tf2_node"),
                            "错误上报被拒绝 [node=%d, code=%d]，继续重试...",
                            node_num, err_code);
            }

            // 5. 两次尝试之间休息一下，避免疯狂重试
            std::this_thread::sleep_for(retry_interval);
        } })
                .detach(); // 分离线程，主线程继续执行
        }
    };
};
RCLCPP_COMPONENTS_REGISTER_NODE(static_tf2::StaticTF2);