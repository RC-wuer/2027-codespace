/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010-2012, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *
 */

/*
 * Author: Paul Bovbel
 */

#include "pointcloud_to_laserscan/pointcloud_to_laserscan_node.hpp"

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <cmath>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "tf2_ros/create_timer_ros.h"
#include "tf2/LinearMath/Quaternion.h"     // 新增：用于四元数
#include "tf2/LinearMath/Matrix3x3.h"      // 新增：用于矩阵转换

namespace pointcloud_to_laserscan
{

// 辅助函数：计算旋转矩阵
void calculateRotationMatrix(double yaw, double pitch, double roll, 
                             double& r11, double& r12, double& r13,
                             double& r21, double& r22, double& r23,
                             double& r31, double& r32, double& r33)
{
    // 绕Z轴旋转 (yaw)
    double cy = cos(yaw);
    double sy = sin(yaw);
    
    // 绕Y轴旋转 (pitch)
    double cp = cos(pitch);
    double sp = sin(pitch);
    
    // 绕X轴旋转 (roll)
    double cr = cos(roll);
    double sr = sin(roll);
    
    // 旋转矩阵 R = Rz(yaw) * Ry(pitch) * Rx(roll)
    r11 = cy * cp;
    r12 = cy * sp * sr - sy * cr;
    r13 = cy * sp * cr + sy * sr;
    
    r21 = sy * cp;
    r22 = sy * sp * sr + cy * cr;
    r23 = sy * sp * cr - cy * sr;
    
    r31 = -sp;
    r32 = cp * sr;
    r33 = cp * cr;
}

// 应用旋转矩阵到点
void applyRotation(double x, double y, double z,
                   double r11, double r12, double r13,
                   double r21, double r22, double r23,
                   double r31, double r32, double r33,
                   double& x_rot, double& y_rot, double& z_rot)
{
    x_rot = r11 * x + r12 * y + r13 * z;
    y_rot = r21 * x + r22 * y + r23 * z;
    z_rot = r31 * x + r32 * y + r33 * z;
}

PointCloudToLaserScanNode::PointCloudToLaserScanNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("pointcloud_to_laserscan", options)
{
  target_frame_ = this->declare_parameter("target_frame", "");
  horizontal_frame_ = this->declare_parameter("horizontal_frame", "horizontal_scan_frame");
  tolerance_ = this->declare_parameter("transform_tolerance", 0.01);
  // TODO(hidmic): adjust default input queue size based on actual concurrency levels
  // achievable by the associated executor
  input_queue_size_ = this->declare_parameter(
    "queue_size", static_cast<int>(std::thread::hardware_concurrency()));
  min_height_ = this->declare_parameter("min_height", std::numeric_limits<double>::min());
  max_height_ = this->declare_parameter("max_height", std::numeric_limits<double>::max());
  angle_min_ = this->declare_parameter("angle_min", -M_PI);
  angle_max_ = this->declare_parameter("angle_max", M_PI);
  angle_increment_ = this->declare_parameter("angle_increment", M_PI / 180.0);
  scan_time_ = this->declare_parameter("scan_time", 1.0 / 30.0);
  range_min_ = this->declare_parameter("range_min", 0.0);
  range_max_ = this->declare_parameter("range_max", std::numeric_limits<double>::max());
  inf_epsilon_ = this->declare_parameter("inf_epsilon", 1.0);
  use_inf_ = this->declare_parameter("use_inf", true);
  
  // 旋转参数
  rotation_yaw_ = this->declare_parameter("rotation_yaw", 0.0);
  rotation_pitch_ = this->declare_parameter("rotation_pitch", 0.0);
  rotation_roll_ = this->declare_parameter("rotation_roll", 0.0);
  
  // 计算旋转矩阵
  calculateRotationMatrix(rotation_yaw_, rotation_pitch_, rotation_roll_,
                         r11_, r12_, r13_,
                         r21_, r22_, r23_,
                         r31_, r32_, r33_);
  
  // 记录旋转参数
  RCLCPP_INFO(this->get_logger(), "Rotation parameters (yaw/pitch/roll): %.3f/%.3f/%.3f rad", 
              rotation_yaw_, rotation_pitch_, rotation_roll_);

  // 发布静态变换，将 target_frame_ 变换到水平坐标系
  publishStaticTransform();

  rclcpp::QoS scan_qos(10);
  scan_qos.reliability(rclcpp::ReliabilityPolicy::Reliable); 
  pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", scan_qos);

  using std::placeholders::_1;
  // if pointcloud target frame specified, we need to filter by transform availability
  if (!target_frame_.empty()) {
    tf2_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_);
    message_filter_ = std::make_unique<MessageFilter>(
      sub_, *tf2_, target_frame_, input_queue_size_,
      this->get_node_logging_interface(),
      this->get_node_clock_interface());
    message_filter_->registerCallback(
      std::bind(&PointCloudToLaserScanNode::cloudCallback, this, _1));
  } else {  // otherwise setup direct subscription
    sub_.registerCallback(std::bind(&PointCloudToLaserScanNode::cloudCallback, this, _1));
  }

  subscription_listener_thread_ = std::thread(
    std::bind(&PointCloudToLaserScanNode::subscriptionListenerThreadLoop, this));
}

PointCloudToLaserScanNode::~PointCloudToLaserScanNode()
{
  alive_.store(false);
  subscription_listener_thread_.join();
}

// 发布静态变换
void PointCloudToLaserScanNode::publishStaticTransform()
{
  // 如果没有设置 target_frame_，则无法发布静态变换
  if (target_frame_.empty()) {
    RCLCPP_WARN(this->get_logger(), "target_frame is empty, cannot publish static transform to %s",
                horizontal_frame_.c_str());
    return;
  }

  static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  geometry_msgs::msg::TransformStamped static_transform;
  static_transform.header.stamp = this->get_clock()->now();
  static_transform.header.frame_id = target_frame_;          // 父坐标系（如 imu_link）
  static_transform.child_frame_id = horizontal_frame_;       // 子坐标系（水平扫描坐标系）

  // 使用 tf2::Matrix3x3 和 tf2::Quaternion 将旋转矩阵转换为四元数
  tf2::Matrix3x3 rot(
    r11_, r12_, r13_,
    r21_, r22_, r23_,
    r31_, r32_, r33_);
  tf2::Quaternion q;
  rot.getRotation(q);
  q = q.inverse();
  static_transform.transform.rotation.x = q.x();
  static_transform.transform.rotation.y = q.y();
  static_transform.transform.rotation.z = q.z();
  static_transform.transform.rotation.w = q.w();
  // 平移保持为零（旋转中心为 target_frame_ 原点）
  static_transform.transform.translation.x = 0.0;
  static_transform.transform.translation.y = 0.0;
  static_transform.transform.translation.z = 0.0;

  static_broadcaster_->sendTransform(static_transform);
  RCLCPP_INFO(this->get_logger(), "Published static transform from %s to %s",
              target_frame_.c_str(), horizontal_frame_.c_str());
}

void PointCloudToLaserScanNode::subscriptionListenerThreadLoop()
{
  rclcpp::Context::SharedPtr context = this->get_node_base_interface()->get_context();

  const std::chrono::milliseconds timeout(100);
  while (rclcpp::ok(context) && alive_.load()) {
    int subscription_count = pub_->get_subscription_count() +
      pub_->get_intra_process_subscription_count();
    if (subscription_count > 0) {
      if (!sub_.getSubscriber()) {
        RCLCPP_INFO(
          this->get_logger(),
          "Got a subscriber to laserscan, starting pointcloud subscriber");
        rclcpp::SensorDataQoS qos;
        qos.keep_last(input_queue_size_);
        sub_.subscribe(this, "cloud_in", qos.get_rmw_qos_profile());
      }
    } else if (sub_.getSubscriber()) {
      RCLCPP_INFO(
        this->get_logger(),
        "No subscribers to laserscan, shutting down pointcloud subscriber");
      sub_.unsubscribe();
    }
    rclcpp::Event::SharedPtr event = this->get_graph_event();
    this->wait_for_graph_change(event, timeout);
  }
  sub_.unsubscribe();
}

void PointCloudToLaserScanNode::cloudCallback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
{
  // build laserscan output
  auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan_msg->header = cloud_msg->header;
  // 扫描消息的坐标系设为水平坐标系
  if (!horizontal_frame_.empty()) {
    scan_msg->header.frame_id = horizontal_frame_;
  } else if (!target_frame_.empty()) {
    // 兼容旧配置：如果没有设置 horizontal_frame_，则使用 target_frame_
    scan_msg->header.frame_id = target_frame_;
  }

  scan_msg->angle_min = angle_min_;
  scan_msg->angle_max = angle_max_;
  scan_msg->angle_increment = angle_increment_;
  scan_msg->time_increment = 0.0;
  scan_msg->scan_time = scan_time_;
  scan_msg->range_min = range_min_;
  scan_msg->range_max = range_max_;

  // determine amount of rays to create
  uint32_t ranges_size = std::ceil(
    (scan_msg->angle_max - scan_msg->angle_min) / scan_msg->angle_increment);

  // determine if laserscan rays with no obstacle data will evaluate to infinity or max_range
  if (use_inf_) {
    scan_msg->ranges.assign(ranges_size, std::numeric_limits<double>::infinity());
  } else {
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_epsilon_);
  }

  // Transform cloud if necessary
  if (!target_frame_.empty() && scan_msg->header.frame_id != cloud_msg->header.frame_id) {
    try {
      auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
      tf2_->transform(*cloud_msg, *cloud, target_frame_, tf2::durationFromSec(tolerance_));
      cloud_msg = cloud;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR_STREAM(this->get_logger(), "Transform failure: " << ex.what());
      return;
    }
  }

  // Iterate through pointcloud
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud_msg, "x"),
    iter_y(*cloud_msg, "y"), iter_z(*cloud_msg, "z");
    iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for nan in point(%f, %f, %f)\n",
        *iter_x, *iter_y, *iter_z);
      continue;
    }

    // 应用旋转矩阵
    double x_rot, y_rot, z_rot;
    applyRotation(*iter_x, *iter_y, *iter_z,
                  r11_, r12_, r13_,
                  r21_, r22_, r23_,
                  r31_, r32_, r33_,
                  x_rot, y_rot, z_rot);

    // 使用旋转后的点进行高度过滤
    if (z_rot > max_height_ || z_rot < min_height_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for height %f not in range (%f, %f)\n",
        z_rot, min_height_, max_height_);
      continue;
    }

    double range = hypot(x_rot, y_rot);
    if (range < range_min_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for range %f below minimum value %f. Point: (%f, %f, %f)",
        range, range_min_, x_rot, y_rot, z_rot);
      continue;
    }
    if (range > range_max_) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for range %f above maximum value %f. Point: (%f, %f, %f)",
        range, range_max_, x_rot, y_rot, z_rot);
      continue;
    }

    double angle = atan2(y_rot, x_rot);
    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "rejected for angle %f not in range (%f, %f)\n",
        angle, scan_msg->angle_min, scan_msg->angle_max);
      continue;
    }

    // overwrite range at laserscan ray if new range is smaller
    int index = (angle - scan_msg->angle_min) / scan_msg->angle_increment;
    if (range < scan_msg->ranges[index]) {
      scan_msg->ranges[index] = range;
    }
  }
  pub_->publish(std::move(scan_msg));
}

}  // namespace pointcloud_to_laserscan

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(pointcloud_to_laserscan::PointCloudToLaserScanNode)