#ifndef KFS_LOCATER_KFS_LOCATER_HPP
#define KFS_LOCATER_KFS_LOCATER_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <interfaces_vis/msg/cam_info.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <interfaces_vis/srv/error_handle.hpp>

#include <opencv2/opencv.hpp>
#include <memory>
#include <cstdint>
#include <string>
#include <thread>
#include <atomic>

// Forward declarations (defined in kfs_locater.cpp)
class ImageProcessor;
class FeaturesDetector;

struct ThresholdConfig
{
    struct HSVConfig
    {
        int hue_low_threshold_ = 30;
        int saturation_low_threshold_ = 80;
        int value_low_threshold_ = 70;
        int hue_sv_wrong_set_to_ = 70;
        int hue_hue_wrong_set_to_ = 70;
        int red_low_threshold_ = 170;
        int red_high_threshold_ = 185;
        int blue_low_threshold_ = 100;
        int blue_high_threshold_ = 124;
    };
    HSVConfig hsv_config_;

    struct FeatureConfig
    {
        int kernel_size_ = 3;
        int gaussian_blur_kernel_size_ = 3;
        int canny_low_threshold_ = 30;
        int canny_high_threshold_ = 100;
        int corner_max_count_ = 100;
        double corner_quality_level_ = 0.01;
        double corner_min_distance_ = 10.0;
        int hough_lines_threshold_ = 20;
        int hough_lines_min_line_length_ = 15;
        int hough_lines_max_line_gap_ = 10;
        float line_merge_angle_thresh_deg_ = 15.0f;
        float line_merge_dist_thresh_ = 50.0f;
        float parallel_angle_tolerance_deg_ = 10.0f;
    };
    FeatureConfig feature_config_;

    struct RegionConfig
    {
        int min_hole_area_ = 100;
        int min_region_area_ = 500;
    };
    RegionConfig region_config_;

    struct MaskConfig
    {
        std::string static_mask_path_ = "mask.png";
        bool use_advanced_segmentation_ = true;
        int morph_close_kernel_size_ = 15;
        float mask_overlap_ratio_threshold_ = 0.5f;
    };
    MaskConfig mask_config_;

    struct CameraConfig
    {
        int camera_index_ = 2;
        int camera_width_ = 1280;
        int camera_height_ = 1024;
        int camera_fps_ = 200;
    };
    CameraConfig camera_config_;

    struct PoseConfig
    {
        float square_side_length_mm_ = 350.0f;
        float fx_ = 340.0f;
        float fy_ = 340.0f;
        float cx_ = 640.0f;
        float cy_ = 360.0f;
        std::string depth_source_ = "simulate";
        float simulate_depth_base_ = 400.0f;

        void set_intrinsics(float fx, float fy, float cx, float cy)
        {
            fx_ = fx;
            fy_ = fy;
            cx_ = cx;
            cy_ = cy;
        }
    };
    PoseConfig pose_config_;

    struct RANSACConfig
    {
        int max_iterations_ = 100;
        float inlier_threshold_ = 5.0f;
        float inlier_ratio_required_ = 0.5f;
    };
    RANSACConfig ransac_config_;

    void load_from_yaml(const std::string &yaml_path);
};

namespace kfs_locater
{

class KfsLocator : public rclcpp::Node
{
public:
    explicit KfsLocator(const rclcpp::NodeOptions &options);
    ~KfsLocator() override;

private:
    ThresholdConfig config_;
    std::unique_ptr<ImageProcessor> image_processor_;
    std::unique_ptr<FeaturesDetector> features_detector_;

    enum class State
    {
        WAITING_CAMERA_INFO,
        RUNNING
    };

    State state_ = State::WAITING_CAMERA_INFO;
    int camera_info_valid_count_ = 0;
    float last_fx_ = 0.0f, last_fy_ = 0.0f, last_cx_ = 0.0f, last_cy_ = 0.0f;
    bool camera_info_verified_ = false;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_image_subscription_;
    rclcpp::Subscription<interfaces_vis::msg::CamInfo>::SharedPtr cam_info_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_publisher_;
    rclcpp::Client<interfaces_vis::srv::ErrorHandle>::SharedPtr error_client_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void handle_error(int8_t error_code);
    void camera_info_callback(const interfaces_vis::msg::CamInfo::SharedPtr msg);
    void image_callback(sensor_msgs::msg::Image::ConstSharedPtr msg);

    bool estimate_pose_pnp(const std::vector<cv::Point2f> &corners_2d,
                           cv::Vec3f &tvec_out, cv::Vec3f &euler_deg_out);

    cv::Mat build_visualization(const cv::Mat &frame,
                                 const std::vector<std::pair<cv::Point2i, cv::Point2i>> &merged_lines,
                                 const std::vector<cv::Point2f> &corners,
                                 bool pose_valid,
                                 const cv::Vec3f &tvec,
                                 const cv::Vec3f &euler_deg);

    bool first_frame_received_ = false;
    int blank_image_count_ = 0;

    // 直接读取 /dev/cam_2k 摄像头
    cv::VideoCapture cap_;
    std::thread processing_thread_;
    std::atomic<bool> running_{true};
    void processing_loop();
};

}  // namespace kfs_locater

#endif  // KFS_LOCATER_KFS_LOCATER_HPP
