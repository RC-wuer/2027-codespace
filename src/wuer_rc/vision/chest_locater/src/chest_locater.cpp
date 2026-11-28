#include "wuer_config/paths.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <yaml-cpp/yaml.h>
#include <nlohmann/json.hpp>

#include <thread>
#include <atomic>
#include <fstream>
#include <functional>

using json = nlohmann::json;

// ===== Config Struct =====
struct ChestConfig
{
    struct CameraConfig
    {
        std::string device = "/dev/cam_2k";
        int width = 1280;
        int height = 1024;
        int fps = 200;
    };

    struct IntrinsicsConfig
    {
        double fx = 340.0;
        double fy = 340.0;
        double cx = 640.0;
        double cy = 360.0;
    };

    struct ExtrinsicsConfig
    {
        double x = 0.2;
        double y = 0.0;
        double z = 0.3;
        double roll = 0.0;   // degrees
        double pitch = 0.0;
        double yaw = 0.0;
    };

    struct HSVConfig
    {
        int hue_low_threshold = 30;
        int saturation_low_threshold = 80;
        int value_low_threshold = 70;
        int hue_sv_wrong_set_to = 70;
        int red_low_threshold = 170;
        int red_high_threshold = 185;
        int blue_low_threshold = 100;
        int blue_high_threshold = 124;
    };

    struct DecisionConfig
    {
        double red_ratio_threshold = 0.15;
        double blue_ratio_threshold = 0.15;
    };

    struct DisplayConfig
    {
        int width = 640;
        int height = 512;
    };

    CameraConfig camera;
    IntrinsicsConfig intrinsics;
    ExtrinsicsConfig extrinsics;
    HSVConfig hsv;
    DecisionConfig decision;
    DisplayConfig display;
    double square_size_mm = 350.0;
    std::string calib_file = "square_calib.json";
    cv::Mat T_map_square;  // 4x4, loaded from JSON calibration

    void load_from_yaml(const std::string &yaml_path)
    {
        try
        {
            YAML::Node config = YAML::LoadFile(yaml_path);

            if (auto cam = config["camera"]; cam)
            {
                camera.device = cam["device"].as<std::string>(camera.device);
                camera.width = cam["width"].as<int>(camera.width);
                camera.height = cam["height"].as<int>(camera.height);
                camera.fps = cam["fps"].as<int>(camera.fps);
            }

            if (auto intr = config["intrinsics"]; intr)
            {
                intrinsics.fx = intr["fx"].as<double>(intrinsics.fx);
                intrinsics.fy = intr["fy"].as<double>(intrinsics.fy);
                intrinsics.cx = intr["cx"].as<double>(intrinsics.cx);
                intrinsics.cy = intr["cy"].as<double>(intrinsics.cy);
            }

            if (auto ext = config["extrinsics"]; ext)
            {
                extrinsics.x = ext["x"].as<double>(extrinsics.x);
                extrinsics.y = ext["y"].as<double>(extrinsics.y);
                extrinsics.z = ext["z"].as<double>(extrinsics.z);
                extrinsics.roll = ext["roll"].as<double>(extrinsics.roll);
                extrinsics.pitch = ext["pitch"].as<double>(extrinsics.pitch);
                extrinsics.yaw = ext["yaw"].as<double>(extrinsics.yaw);
            }

            if (auto h = config["hsv"]; h)
            {
                hsv.hue_low_threshold = h["hue_low_threshold"].as<int>(hsv.hue_low_threshold);
                hsv.saturation_low_threshold = h["saturation_low_threshold"].as<int>(hsv.saturation_low_threshold);
                hsv.value_low_threshold = h["value_low_threshold"].as<int>(hsv.value_low_threshold);
                hsv.hue_sv_wrong_set_to = h["hue_sv_wrong_set_to"].as<int>(hsv.hue_sv_wrong_set_to);
                hsv.red_low_threshold = h["red_low_threshold"].as<int>(hsv.red_low_threshold);
                hsv.red_high_threshold = h["red_high_threshold"].as<int>(hsv.red_high_threshold);
                hsv.blue_low_threshold = h["blue_low_threshold"].as<int>(hsv.blue_low_threshold);
                hsv.blue_high_threshold = h["blue_high_threshold"].as<int>(hsv.blue_high_threshold);
            }

            if (auto d = config["decision"]; d)
            {
                decision.red_ratio_threshold = d["red_ratio_threshold"].as<double>(decision.red_ratio_threshold);
                decision.blue_ratio_threshold = d["blue_ratio_threshold"].as<double>(decision.blue_ratio_threshold);
            }

            if (auto disp = config["display"]; disp)
            {
                display.width = disp["width"].as<int>(display.width);
                display.height = disp["height"].as<int>(display.height);
            }

            square_size_mm = config["square_size_mm"].as<double>(square_size_mm);
            calib_file = config["calib_file"].as<std::string>(calib_file);
        }
        catch (const std::exception &e)
        {
            std::cerr << "[ChestConfig] Failed to load YAML: " << e.what() << " — using defaults" << std::endl;
        }
    }
};

// ===== ImageProcessor (HSV preprocessing, matching Python preprocess_h) =====
class ImageProcessor
{
private:
    ChestConfig &config_;

public:
    explicit ImageProcessor(ChestConfig &config) : config_(config) {}

    /// HSV preprocessing pipeline: GaussianBlur → BGR→HSV → red-mode H adjustment → S/V filter → hue connector
    /// Produces an H-channel image where red pixels have H in [red_low, red_high]
    /// and blue pixels have H in [blue_low, blue_high] after the same red-mode adjustments.
    void preprocess(const cv::Mat &image_input, std::vector<cv::Mat> &cache, cv::Mat &h_output)
    {
        cv::Mat &blurred = cache[0];
        cv::GaussianBlur(image_input, blurred, cv::Size(3, 3), 0);

        cv::Mat &hsv_image = cache[5];
        cv::cvtColor(blurred, hsv_image, cv::COLOR_BGR2HSV);

        cv::split(hsv_image, cache);  // cache[0]=H, cache[1]=S, cache[2]=V

        cv::Mat &h_image = cache[0];
        cv::Mat &s_image = cache[1];
        cv::Mat &v_image = cache[2];

        // Red-mode color control: inRange red hues [170, 185]
        cv::Mat &red_mask = cache[3];
        cv::inRange(h_image, config_.hsv.red_low_threshold, config_.hsv.red_high_threshold, red_mask);
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
        cv::morphologyEx(red_mask, red_mask, cv::MORPH_CLOSE, kernel);

        // Build a hue channel where matched pixels get their original hue, others get a "wrong" value
        cv::Mat &color_choosed = cache[5];
        color_choosed = cv::Mat::ones(h_image.size(), CV_8UC1) * config_.hsv.hue_low_threshold;
        int mid_hue = (config_.hsv.red_low_threshold + config_.hsv.red_high_threshold) / 2;
        color_choosed.setTo(mid_hue, red_mask);

        // S/V filter: low S or low V pixels → hue set to "wrong" value
        cv::Mat &sv_mask = cache[3];
        cv::compare(s_image, config_.hsv.saturation_low_threshold, sv_mask, cv::CMP_LT);
        cv::Mat &v_mask = cache[4];
        cv::compare(v_image, config_.hsv.value_low_threshold, v_mask, cv::CMP_LT);
        cv::bitwise_or(sv_mask, v_mask, sv_mask);
        color_choosed.setTo(config_.hsv.hue_sv_wrong_set_to, sv_mask);

        // Hue connector: pixels with original H < hue_low_threshold → H+180 (wraps red around 0)
        h_output = color_choosed.clone();
        cv::Mat &low_h_mask = cache[3];
        cv::compare(h_image, config_.hsv.hue_low_threshold, low_h_mask, cv::CMP_LT);
        cv::add(h_image, 180, h_output, low_h_mask);
    }
};

// ===== ChestLocater Node =====
class ChestLocater : public rclcpp::Node
{
public:
    explicit ChestLocater(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
        : rclcpp::Node("chest_locater", options), image_processor_(config_)
    {
        // Load config
        config_.load_from_yaml(wuer_config::config_path("chest_locater.yaml"));
        RCLCPP_INFO(get_logger(), "Config loaded: camera=%s %dx%d@%d, square=%.0fmm, calib=%s",
                    config_.camera.device.c_str(), config_.camera.width, config_.camera.height,
                    config_.camera.fps, config_.square_size_mm, config_.calib_file.c_str());

        // Open camera
        cap_.open(config_.camera.device, cv::CAP_V4L2);
        if (!cap_.isOpened())
        {
            RCLCPP_ERROR(get_logger(), "Cannot open %s", config_.camera.device.c_str());
            return;
        }
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, config_.camera.width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.camera.height);
        cap_.set(cv::CAP_PROP_FPS, config_.camera.fps);

        double actual_w = cap_.get(cv::CAP_PROP_FRAME_WIDTH);
        double actual_h = cap_.get(cv::CAP_PROP_FRAME_HEIGHT);
        RCLCPP_INFO(get_logger(), "Camera %s: %.0fx%.0f", config_.camera.device.c_str(), actual_w, actual_h);

        // Precompute geometry
        init_geometry();

        // TF2
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Debug image publisher
        debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>("/chest_locater/debug_image", 10);

        // Load calibration
        load_calibration(config_.calib_file);

        // Start capture thread
        running_ = true;
        capture_thread_ = std::thread(&ChestLocater::capture_loop, this);
        RCLCPP_INFO(get_logger(), "ChestLocater ready");
    }

    ~ChestLocater() override
    {
        running_ = false;
        if (capture_thread_.joinable())
            capture_thread_.join();
        if (cap_.isOpened())
            cap_.release();
        cv::destroyAllWindows();
    }

private:
    // ===== Math Utilities =====

    static cv::Mat euler_to_R(double roll, double pitch, double yaw)
    {
        double cr = std::cos(roll), sr = std::sin(roll);
        double cp = std::cos(pitch), sp = std::sin(pitch);
        double cy = std::cos(yaw), sy = std::sin(yaw);
        return (cv::Mat_<double>(3, 3) <<
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr);
    }

    static cv::Mat quat_to_R(double qx, double qy, double qz, double qw)
    {
        return (cv::Mat_<double>(3, 3) <<
            1 - 2 * qy * qy - 2 * qz * qz, 2 * qx * qy - 2 * qz * qw, 2 * qx * qz + 2 * qy * qw,
            2 * qx * qy + 2 * qz * qw, 1 - 2 * qx * qx - 2 * qz * qz, 2 * qy * qz - 2 * qx * qw,
            2 * qx * qz - 2 * qy * qw, 2 * qy * qz + 2 * qx * qw, 1 - 2 * qx * qx - 2 * qy * qy);
    }

    static cv::Mat invert_transform(const cv::Mat &T)
    {
        // T is 4x4: [R | t; 0 0 0 1] → T_inv = [R^T | -R^T*t; 0 0 0 1]
        cv::Mat R = T(cv::Rect(0, 0, 3, 3));
        cv::Mat t = T(cv::Rect(3, 0, 1, 3));
        cv::Mat Ti = cv::Mat::eye(4, 4, CV_64F);
        cv::Mat RT = R.t();
        RT.copyTo(Ti(cv::Rect(0, 0, 3, 3)));
        Ti(cv::Rect(3, 0, 1, 3)) = -RT * t;
        return Ti;
    }

    // ===== Geometry Initialization =====

    void init_geometry()
    {
        // Camera matrix K
        K_ = (cv::Mat_<double>(3, 3) <<
            config_.intrinsics.fx, 0, config_.intrinsics.cx,
            0, config_.intrinsics.fy, config_.intrinsics.cy,
            0, 0, 1);

        // T_cam_base: camera_link → base_link (from extrinsics)
        double roll_rad = config_.extrinsics.roll * CV_PI / 180.0;
        double pitch_rad = config_.extrinsics.pitch * CV_PI / 180.0;
        double yaw_rad = config_.extrinsics.yaw * CV_PI / 180.0;
        cv::Mat R_cb = euler_to_R(roll_rad, pitch_rad, yaw_rad);
        cv::Mat t_cb = (cv::Mat_<double>(3, 1) <<
            config_.extrinsics.x, config_.extrinsics.y, config_.extrinsics.z);

        T_cam_base_ = cv::Mat::eye(4, 4, CV_64F);
        R_cb.copyTo(T_cam_base_(cv::Rect(0, 0, 3, 3)));
        t_cb.copyTo(T_cam_base_(cv::Rect(3, 0, 1, 3)));

        // T_base_cam: base_link → camera_link (inverse)
        T_base_cam_ = invert_transform(T_cam_base_);

        // Square 3D model (4 corners in square-local frame, homogeneous)
        double L = config_.square_size_mm;
        square_3d_ = (cv::Mat_<double>(4, 4) <<
            0, 0, 0, 1,
            L, 0, 0, 1,
            L, L, 0, 1,
            0, L, 0, 1);
    }

    // ===== Calibration Loading =====

    bool load_calibration(const std::string &path)
    {
        std::ifstream f(path);
        if (!f.is_open())
        {
            RCLCPP_WARN(get_logger(), "Calibration file not found: %s — projection disabled", path.c_str());
            return false;
        }
        try
        {
            json data = json::parse(f);
            auto &mat = data["T_map_square"];
            config_.T_map_square = cv::Mat::eye(4, 4, CV_64F);
            for (int r = 0; r < 4; r++)
                for (int c = 0; c < 4; c++)
                    config_.T_map_square.at<double>(r, c) = mat[r][c].get<double>();
            RCLCPP_INFO(get_logger(), "Loaded calibration: %s", path.c_str());
            return true;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(get_logger(), "Failed to parse calibration JSON: %s", e.what());
            return false;
        }
    }

    // ===== TF Update =====

    void update_pose()
    {
        try
        {
            current_transform_ = tf_buffer_->lookupTransform(
                "map", "base_link", tf2::TimePointZero, std::chrono::milliseconds(100));
            pose_valid_ = true;
        }
        catch (const std::exception &)
        {
            pose_valid_ = false;
        }
    }

    cv::Mat get_T_map_base()
    {
        const auto &q = current_transform_.transform.rotation;
        const auto &t = current_transform_.transform.translation;
        cv::Mat R = quat_to_R(q.x, q.y, q.z, q.w);
        cv::Mat T = cv::Mat::eye(4, 4, CV_64F);
        R.copyTo(T(cv::Rect(0, 0, 3, 3)));
        T.at<double>(0, 3) = t.x;
        T.at<double>(1, 3) = t.y;
        T.at<double>(2, 3) = t.z;
        return T;
    }

    // ===== Projection =====

    std::vector<cv::Point2f> project_square(const cv::Mat &T_cam_square)
    {
        // Transform 3D square corners to camera frame: pts_cam = T_cam_square @ square_3d^T
        cv::Mat pts_cam_h = T_cam_square * square_3d_.t();  // 4x4 @ 4x4 = 4x4
        std::vector<cv::Point2f> img_pts(4);
        for (int i = 0; i < 4; i++)
        {
            double x = pts_cam_h.at<double>(0, i);
            double y = pts_cam_h.at<double>(1, i);
            double z = pts_cam_h.at<double>(2, i);
            if (z < 1.0) z = 1.0;  // avoid division by zero / behind-camera
            img_pts[i] = cv::Point2f(
                static_cast<float>(K_.at<double>(0, 0) * x / z + K_.at<double>(0, 2)),
                static_cast<float>(K_.at<double>(1, 1) * y / z + K_.at<double>(1, 2)));
        }
        return img_pts;
    }

    // ===== Main Capture Loop =====

    void capture_loop()
    {
        std::vector<cv::Mat> cache(6);
        auto last_log = std::chrono::steady_clock::now();

        while (rclcpp::ok() && running_)
        {
            cv::Mat frame;
            cap_ >> frame;
            if (frame.empty())
                continue;

            // HSV preprocessing (red-mode, same as Python preprocess_h)
            cv::Mat h_processed;
            image_processor_.preprocess(frame, cache, h_processed);

            // Update TF
            update_pose();

            // Build visualization
            cv::Mat vis = frame.clone();
            std::string verdict = "NONE";
            cv::Scalar verdict_color(128, 128, 128);
            double r_ratio = 0.0, b_ratio = 0.0;
            std::vector<cv::Point2f> pts_img;

            bool calib_ok = !config_.T_map_square.empty();
            if (pose_valid_ && calib_ok)
            {
                cv::Mat T_map_base = get_T_map_base();
                cv::Mat T_map_cam = T_map_base * T_base_cam_;
                cv::Mat T_cam_map = invert_transform(T_map_cam);
                cv::Mat T_cam_square = T_cam_map * config_.T_map_square;

                pts_img = project_square(T_cam_square);

                // Convert to integer points for fillPoly
                std::vector<cv::Point> pts_int;
                for (const auto &p : pts_img)
                    pts_int.push_back(cv::Point(static_cast<int>(p.x), static_cast<int>(p.y)));

                // Quadrilateral mask
                cv::Mat mask = cv::Mat::zeros(frame.size(), CV_8UC1);
                cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{pts_int}, 255);
                int total_px = std::max(1, cv::countNonZero(mask));

                // Count red pixels inside mask
                cv::Mat red_mask;
                cv::inRange(h_processed, config_.hsv.red_low_threshold,
                            config_.hsv.red_high_threshold, red_mask);
                cv::bitwise_and(red_mask, mask, red_mask);
                int red_px = cv::countNonZero(red_mask);

                // Count blue pixels inside mask
                cv::Mat blue_mask;
                cv::inRange(h_processed, config_.hsv.blue_low_threshold,
                            config_.hsv.blue_high_threshold, blue_mask);
                cv::bitwise_and(blue_mask, mask, blue_mask);
                int blue_px = cv::countNonZero(blue_mask);

                r_ratio = static_cast<double>(red_px) / total_px;
                b_ratio = static_cast<double>(blue_px) / total_px;

                // Classify
                if (r_ratio > config_.decision.red_ratio_threshold)
                {
                    verdict = "RED";
                    verdict_color = cv::Scalar(0, 0, 255);
                }
                else if (b_ratio > config_.decision.blue_ratio_threshold)
                {
                    verdict = "BLUE";
                    verdict_color = cv::Scalar(255, 0, 0);
                }

                // Draw overlay
                cv::polylines(vis, pts_int, true, cv::Scalar(0, 255, 255), 2);
                cv::Mat overlay = vis.clone();
                cv::fillPoly(overlay, std::vector<std::vector<cv::Point>>{pts_int}, verdict_color);
                cv::addWeighted(vis, 0.5, overlay, 0.5, 0, vis);

                char buf[64];
                snprintf(buf, sizeof(buf), "%s R=%.0f%% B=%.0f%%", verdict.c_str(),
                         r_ratio * 100, b_ratio * 100);
                cv::putText(vis, buf, cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX,
                            0.8, verdict_color, 2);
            }

            // Status overlays
            if (pose_valid_)
            {
                double yaw = std::atan2(
                    2 * (current_transform_.transform.rotation.w * current_transform_.transform.rotation.z +
                         current_transform_.transform.rotation.x * current_transform_.transform.rotation.y),
                    1 - 2 * (current_transform_.transform.rotation.y * current_transform_.transform.rotation.y +
                             current_transform_.transform.rotation.z * current_transform_.transform.rotation.z));
                char buf[64];
                snprintf(buf, sizeof(buf), "(%.2f, %.2f) %.0f deg",
                         current_transform_.transform.translation.x,
                         current_transform_.transform.translation.y,
                         yaw * 180.0 / CV_PI);
                cv::putText(vis, buf, cv::Point(10, vis.rows - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
            }
            else
            {
                cv::putText(vis, "NO TF", cv::Point(10, vis.rows - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
            }

            {
                const char *calib_str = calib_ok ? "CALIB OK" : "NO CALIB";
                cv::Scalar calib_color = calib_ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
                cv::putText(vis, calib_str, cv::Point(vis.cols - 150, vis.rows - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, calib_color, 1);
            }

            // Publish debug image
            try
            {
                auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", vis).toImageMsg();
                debug_msg->header.stamp = this->get_clock()->now();
                debug_image_pub_->publish(*debug_msg);
            }
            catch (const cv_bridge::Exception &e)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
            }

            // Periodic console log
            auto now = std::chrono::steady_clock::now();
            if (now - last_log > std::chrono::seconds(2))
            {
                if (pose_valid_ && calib_ok)
                {
                    RCLCPP_INFO(get_logger(), "(%.1f, %.1f) | R=%.1f%% B=%.1f%%",
                                current_transform_.transform.translation.x,
                                current_transform_.transform.translation.y,
                                r_ratio * 100, b_ratio * 100);
                }
                else
                {
                    RCLCPP_INFO(get_logger(), "%s | %s",
                                pose_valid_ ? "TF OK" : "NO TF",
                                calib_ok ? "CALIB OK" : "NO CALIB");
                }
                last_log = now;
            }

            // OpenCV display (resized)
            cv::Mat disp;
            cv::resize(vis, disp, cv::Size(config_.display.width, config_.display.height));
            cv::imshow("Chest Detector", disp);
            if (cv::waitKey(1) == 'q')
                running_ = false;
        }
    }

    // ===== Members =====

    ChestConfig config_;
    ImageProcessor image_processor_;
    cv::VideoCapture cap_;

    // TF2
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    geometry_msgs::msg::TransformStamped current_transform_;
    bool pose_valid_ = false;

    // Precomputed geometry
    cv::Mat K_;            // 3x3
    cv::Mat T_cam_base_;   // 4x4, camera → base
    cv::Mat T_base_cam_;   // 4x4, base → camera
    cv::Mat square_3d_;    // 4x4 homogeneous corners

    // Debug image publishing
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;

    // Capture thread
    std::thread capture_thread_;
    std::atomic<bool> running_{true};
};

RCLCPP_COMPONENTS_REGISTER_NODE(ChestLocater)
