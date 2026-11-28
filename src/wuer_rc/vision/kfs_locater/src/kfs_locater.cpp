#include "wuer_config/paths.hpp"
#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
#include <map>
#include <algorithm>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <interfaces_vis/msg/cam_info.hpp>
#include <interfaces_vis/shared_constants.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <chrono>
#include <cstdlib>
#include <interfaces_vis/srv/error_handle.hpp>
#include "kfs_locater/error_code_defs.hpp"
#include "kfs_locater/kfs_locater.hpp"

void ThresholdConfig::load_from_yaml(const std::string &yaml_path)
{
    cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        return;
    }
    fs["hsv_config"]["hue_low_threshold"] >> hsv_config_.hue_low_threshold_;
    fs["hsv_config"]["saturation_low_threshold"] >> hsv_config_.saturation_low_threshold_;
    fs["hsv_config"]["value_low_threshold"] >> hsv_config_.value_low_threshold_;
    fs["hsv_config"]["hue_sv_wrong_set_to"] >> hsv_config_.hue_sv_wrong_set_to_;
    fs["hsv_config"]["hue_hue_wrong_set_to"] >> hsv_config_.hue_hue_wrong_set_to_;
    fs["hsv_config"]["red_low_threshold"] >> hsv_config_.red_low_threshold_;
    fs["hsv_config"]["red_high_threshold"] >> hsv_config_.red_high_threshold_;
    fs["hsv_config"]["blue_low_threshold"] >> hsv_config_.blue_low_threshold_;
    fs["hsv_config"]["blue_high_threshold"] >> hsv_config_.blue_high_threshold_;

    fs["feature_config"]["kernel_size"] >> feature_config_.kernel_size_;
    fs["feature_config"]["canny_low_threshold"] >> feature_config_.canny_low_threshold_;
    fs["feature_config"]["canny_high_threshold"] >> feature_config_.canny_high_threshold_;
    fs["feature_config"]["corner_max_count"] >> feature_config_.corner_max_count_;
    fs["feature_config"]["corner_quality_level"] >> feature_config_.corner_quality_level_;
    fs["feature_config"]["corner_min_distance"] >> feature_config_.corner_min_distance_;
    fs["feature_config"]["hough_lines_threshold"] >> feature_config_.hough_lines_threshold_;
    fs["feature_config"]["hough_lines_min_line_length"] >> feature_config_.hough_lines_min_line_length_;
    fs["feature_config"]["hough_lines_max_line_gap"] >> feature_config_.hough_lines_max_line_gap_;
    fs["feature_config"]["line_merge_angle_thresh_deg"] >> feature_config_.line_merge_angle_thresh_deg_;
    fs["feature_config"]["line_merge_dist_thresh"] >> feature_config_.line_merge_dist_thresh_;
    fs["feature_config"]["parallel_angle_tolerance_deg"] >> feature_config_.parallel_angle_tolerance_deg_;

    cv::FileNode region_node = fs["region_config"];
    if (!region_node.empty())
    {
        region_node["min_hole_area"] >> region_config_.min_hole_area_;
        region_node["min_region_area"] >> region_config_.min_region_area_;
    }

    cv::FileNode mask_node = fs["mask_config"];
    if (!mask_node.empty())
    {
        mask_node["static_mask_path"] >> mask_config_.static_mask_path_;
        mask_node["use_advanced_segmentation"] >> mask_config_.use_advanced_segmentation_;
        mask_node["morph_close_kernel_size"] >> mask_config_.morph_close_kernel_size_;
        mask_node["mask_overlap_ratio_threshold"] >> mask_config_.mask_overlap_ratio_threshold_;
    }
    cv::FileNode pose_node = fs["pose_config"];
    if (!pose_node.empty())
    {
        pose_node["square_side_length_mm"] >> pose_config_.square_side_length_mm_;
        pose_node["fx"] >> pose_config_.fx_;
        pose_node["fy"] >> pose_config_.fy_;
        pose_node["cx"] >> pose_config_.cx_;
        pose_node["cy"] >> pose_config_.cy_;
        pose_node["depth_source"] >> pose_config_.depth_source_;
        pose_node["simulate_depth_base"] >> pose_config_.simulate_depth_base_;
    }

    cv::FileNode camera_node = fs["camera_config"];
    if (!camera_node.empty())
    {
        camera_node["camera_index"] >> camera_config_.camera_index_;
        camera_node["camera_width"] >> camera_config_.camera_width_;
        camera_node["camera_height"] >> camera_config_.camera_height_;
        camera_node["camera_fps"] >> camera_config_.camera_fps_;
    }

    cv::FileNode ransac_node = fs["ransac_config"];
    if (!ransac_node.empty())
    {
        ransac_node["max_iterations"] >> ransac_config_.max_iterations_;
        ransac_node["inlier_threshold"] >> ransac_config_.inlier_threshold_;
        ransac_node["inlier_ratio_required"] >> ransac_config_.inlier_ratio_required_;
    }
    fs.release();
}

struct LineInfo
{
    cv::Point2f p1, p2;
    float length;
    float angle;
};

class LineCaculateFunc
{
public:
    /**
     * @brief 计算两点之间的距离
     *
     * @param p1
     * @param p2
     * @return float
     */
    inline float distance(const cv::Point2f &p1, const cv::Point2f &p2)
    {
        return cv::norm(p1 - p2);
    }

    /**
     * @brief 计算线的角度
     *
     *
     * @param line cv::Vec4i
     * @return float 线的角度
     */
    inline float line_angle(const cv::Vec4i &line)
    {
        float dx = line[2] - line[0];
        float dy = line[3] - line[1];
        float angle = std::atan2(dy, dx) * 180.0 / CV_PI;

        if (angle < 0)
        {
            angle += 180.0;
        }
        return angle;
    }
    /**
     * @brief 计算两条线段之间的距离
     *
     * @param[in] line1 第一条线段 cv::Vec4i(x1,y1,x2,y2)
     * @param[in] line2 第二条线段 cv::Vec4i(x1,y1,x2,y2)
     * @return 距离值（像素）
     *
     * @details
     * 如果两条线段相交或共线，返回0。
     * 否则计算四个端点到另一条线段的垂距，取最小和最大的平均值。
     */
    float line_segment_distance(const cv::Vec4i &line1, const cv::Vec4i &line2)
    {
        cv::Point2f p1(line1[0], line1[1]), p2(line1[2], line1[3]);
        cv::Point2f q1(line2[0], line2[1]), q2(line2[2], line2[3]);

        // 判两段是否相交
        cv::Point2f r = p2 - p1;
        cv::Point2f s = q2 - q1;
        float r_cross_s = r.cross(s);
        cv::Point2f q_p = q1 - p1;
        float q_p_cross_r = q_p.cross(r);

        float t = q_p.cross(s) / r_cross_s;
        float u = q_p_cross_r / r_cross_s;

        if (std::abs(r_cross_s) < 1e-6f || (t >= 0 && t <= 1 && u >= 0 && u <= 1))
        {
            return 0.0f; // 相交或共线
        }

        float d1 = point_to_line_distance(p1, q1, q2);
        float d2 = point_to_line_distance(p2, q1, q2);
        float d3 = point_to_line_distance(q1, p1, p2);
        float d4 = point_to_line_distance(q2, p1, p2);

        float min_dist = std::min({d1, d2, d3, d4});
        float max_dist = std::max({d1, d2, d3, d4});
        return (min_dist + max_dist) / 2.0f;
    }
    /**
     * @brief 计算点到线段的距离
     *
     * @param[in] point_input 待计算的点
     * @param[in] line_p1 线段起点
     * @param[in] line_p2 线段终点
     * @return 点到线段的垂距（像素）
     *
     * @details
     * 计算点到线段的垂直距离：
     * 1. 如果线段退化为点，返回点到该点的距离
     * 2. 否则计算投影参数 t ∈ [0,1]
     * 3. 投影点 = p1 + t*(p2-p1)
     * 4. 返回输入点到投影点的距离
     */
    float point_to_line_distance(const cv::Point2f &point_input, const cv::Point2f &line_p1, const cv::Point2f &line_p2)
    {
        cv::Point2f line = line_p2 - line_p1;
        cv::Point2f point_to_line_p1 = point_input - line_p1;
        float line_sqrtlen = line.dot(line);
        if (line_sqrtlen == 0)
            return distance(point_input, line_p1);
        float t = point_to_line_p1.dot(line) / line_sqrtlen;
        t = std::max(0.0f, std::min(1.0f, t));
        cv::Point2f projection = line_p1 + t * line;
        return distance(point_input, projection);
    }
    /**
     * @brief 分析并分组线段
     *
     * @param[in] lines 输入的线段集合
     * @param[in] angle_thresh 角度分组阈值（度），默认10.0
     *
     * @details
     * 根据角度将线段分组：
     * 1. 将 cv::Vec4i 转换为 LineInfo
     * 2. 计算每条线段的长度和角度
     * 3. 按角度差异 <= angle_thresh 进行分组
     * 4. 每组内计算线段间的最大间距
     *
     * @note 此函数目前只做分析，分组结果未返回使用
     */
    void analyze_line_groups(const std::vector<cv::Vec4i> &lines, float angle_thresh = 10.0)

    {
        if (lines.empty())
        {
            return;
        }

        /// 线段映射到LineGroup
        std::vector<LineInfo> line_infos;
        for (const auto &line : lines)
        {
            LineInfo line_info;
            line_info.p1 = cv::Point2f(line[0], line[1]);
            line_info.p2 = cv::Point2f(line[2], line[3]);
            line_info.length = distance(line_info.p1, line_info.p2);
            line_info.angle = line_angle(line);
            line_infos.push_back(line_info);
        }

        /// 分组线段
        std::vector<std::vector<LineInfo>> line_groups_seperated;
        std::vector<bool> line_used(line_infos.size(), false);

        for (size_t i = 0; i < line_infos.size(); ++i)
        {
            if (line_used[i])
            {
                continue;
            }
            std::vector<LineInfo> line_group;
            line_group.push_back(line_infos[i]);
            line_used[i] = true;
            for (size_t j = 0; j < line_infos.size(); ++j)
            {
                if (line_used[j])
                {
                    continue;
                }
                float diff = std::abs(line_infos[i].angle - line_infos[j].angle);
                diff = std::min(diff, 180.0f - diff);
                if (diff <= angle_thresh)
                {
                    line_group.push_back(line_infos[j]);
                    line_used[j] = true;
                }
            }
            line_groups_seperated.push_back(line_group);
        }

        /// 信息解算
        for (size_t group_index_count = 0; group_index_count < line_groups_seperated.size(); ++group_index_count)
        {
            const auto &line_group = line_groups_seperated[group_index_count];
            if (line_group.size() < 2 || line_group.size() > 3)
            {
                continue;
            }
            float max_distance = 0.0f;
            for (size_t i = 0; i < line_group.size(); ++i)
            {
                for (size_t j = 0; j < line_group.size(); ++j)
                {
                    std::vector<float> line_group_distances;
                    line_group_distances.push_back(point_to_line_distance(line_group[i].p1, line_group[j].p1, line_group[j].p2));
                    line_group_distances.push_back(point_to_line_distance(line_group[i].p2, line_group[j].p1, line_group[j].p2));
                    line_group_distances.push_back(point_to_line_distance(line_group[j].p1, line_group[i].p1, line_group[i].p2));
                    line_group_distances.push_back(point_to_line_distance(line_group[j].p2, line_group[i].p1, line_group[i].p2));
                    float spacing = *std::max_element(line_group_distances.begin(), line_group_distances.end());
                    if (spacing > max_distance)
                    {
                        max_distance = spacing;
                    }
                }
            }
        }
    }
};

/**
 * @brief 计算两条线段的交点
 * @return 交点像素坐标，如果平行则返回 std::nullopt
 */
inline std::optional<cv::Point2i> line_intersection(cv::Point2i p1, cv::Point2i p2,
                                                     cv::Point2i p3, cv::Point2i p4)
{
    float denom = (p1.x - p2.x) * (p3.y - p4.y) - (p1.y - p2.y) * (p3.x - p4.x);
    if (std::abs(denom) < 1e-6f)
        return std::nullopt;
    float px = ((p1.x * p2.y - p1.y * p2.x) * (p3.x - p4.x) -
                (p1.x - p2.x) * (p3.x * p4.y - p3.y * p4.x)) / denom;
    float py = ((p1.x * p2.y - p1.y * p2.x) * (p3.y - p4.y) -
                (p1.y - p2.y) * (p3.x * p4.y - p3.y * p4.x)) / denom;
    return cv::Point2i(static_cast<int>(px), static_cast<int>(py));
}

class ImageProcessor
{

private:
    ThresholdConfig &config_;
    /////////////////////////////////ImagePreProcess 相关函数///////////////////////////////////////
public:
    ImageProcessor(ThresholdConfig &config) : config_(config) {}
    void image_pre_processer(const cv::Mat &image_input, std::vector<cv::Mat> &cache, cv::Mat &h_output, const cv::Mat &banned_area, const bool is_red)
    {
        cv::Mat &blurred = cache[0];
        /// 高斯模糊
        cv::GaussianBlur(image_input, blurred, cv::Size(config_.feature_config_.gaussian_blur_kernel_size_, config_.feature_config_.gaussian_blur_kernel_size_), 0);

        cv::Mat &hsv_image = cache[5];
        /// 转换为hsv图像
        cv::cvtColor(blurred, hsv_image, cv::COLOR_BGR2HSV);
        /// 分离通道
        cv::split(hsv_image, cache);
        cv::Mat &h_image = cache[0];
        cv::Mat &s_image = cache[1];
        cv::Mat &v_image = cache[2];
        cv::Mat &color_choosed = cache[5];
        color_mode_ctrl(h_image, is_red, color_choosed, cache[3], cache[4]);
        h_image = color_choosed.clone();
        cv::Mat &s_cache = cache[3];
        cv::Mat &v_cache = cache[4];
        cv::Mat &h_sv_processed = cache[5];
        /// 过滤sv通道
        saturation_and_value_filter(h_image, s_image, v_image, s_cache, v_cache, h_sv_processed);
        /// 连接h通道的红色相
        hue_channel_connector(h_sv_processed, h_image, h_output);
        /// 排除固定遮挡物区域
        image_filter_with_banned_area(banned_area, h_output, cache[5]);
    }

private:
    /**
     * @brief 颜色控制，将h通道中不在红色或者蓝色范围的像素设置为固定值
     *
     * @param h_input 输入的h通道
     * @param is_red 是否为红色
     * @param h_output 输出的h通道
     */
    void color_mode_ctrl(const cv::Mat &h_input, bool is_red, cv::Mat &h_output, cv::Mat &cache_1, cv::Mat &cache_2)
    {
        int low_threshold = 0;
        int high_threshold = 0;
        if (is_red)
        {
            low_threshold = config_.hsv_config_.red_low_threshold_;
            high_threshold = config_.hsv_config_.red_high_threshold_;
        }
        else
        {
            low_threshold = config_.hsv_config_.blue_low_threshold_;
            high_threshold = config_.hsv_config_.blue_high_threshold_;
        }
        /// 划定上下限，取h通道中在范围内的像素设置为固定值，不在范围内的像素设为0
        cv::Mat &compare_h_mask = cache_1;
        cv::inRange(h_input, low_threshold, high_threshold, compare_h_mask);
        /// 闭运算
        cv::Mat &kernel = cache_2;
        kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(config_.feature_config_.kernel_size_, config_.feature_config_.kernel_size_));
        cv::Mat &filled_hue = cache_1;
        cv::morphologyEx(compare_h_mask, filled_hue, cv::MORPH_CLOSE, kernel);
        /// 填充h通道
        h_output = cv::Mat::ones(h_input.size(), h_input.type()) * config_.hsv_config_.hue_hue_wrong_set_to_;
        h_output.setTo((low_threshold + high_threshold) / 2, filled_hue);
    }

    /**
     * @brief h通道连接器，将h通道中低于阈值的部分加180，连接红色区域
     * @details 截取指定
     * @warning 该函数会改变输入的h通道到180以上！注意不得将此通道和sv重新合并输出。h通道上下限未知，可能伸到255！
     * @param h_input 输入的h通道
     * @param cache 缓存矩阵
     * @param h_output 输出的h通道
     */

    void hue_channel_connector(const cv::Mat &h_input, cv::Mat &cache, cv::Mat &h_output)
    {
        cv::Mat &mask = cache;
        /// 低于阈值的h通道区域
        cv::compare(h_input, config_.hsv_config_.hue_low_threshold_, mask, cv::CMP_LT);
        /// 加过180的低于阈值的h通道区域
        cv::add(h_input, config_.hsv_config_.hue_sv_wrong_set_to_, h_output, mask);
    }

    /**
     * @brief s,v通道过滤器，将低于阈值的部分设为阈值
     *
     * @param h_input 待过滤的h通道
     * @param s_input 输入的s通道
     * @param v_input 输入的v通道
     * @param s_cache 缓存s通道矩阵
     * @param v_cache 缓存v通道矩阵
     * @param h_output 过滤后的h通道
     */
    void saturation_and_value_filter(const cv::Mat &h_input, const cv::Mat &s_input, const cv::Mat &v_input, cv::Mat &s_cache, cv::Mat &v_cache, cv::Mat &h_output)
    {
        h_output = h_input.clone();
        cv::compare(s_input, config_.hsv_config_.saturation_low_threshold_, s_cache, cv::CMP_LT);
        cv::compare(v_input, config_.hsv_config_.value_low_threshold_, v_cache, cv::CMP_LT);
        cv::bitwise_or(s_cache, v_cache, s_cache); /// 节约存储，直接用s_cache代为sv_cache
        h_output.setTo(config_.hsv_config_.hue_sv_wrong_set_to_, s_cache);
    }

    /**
     * @brief 图像过滤，将固定的遮蔽物从图像排除
     * @details 将固定遮蔽物区域置0，实现排除。
     * @param banned_area 固定遮蔽物区域，需要排除，二值化图像（非0区域为遮蔽物）
     * @param image 待操作的图像
     * @param cache 缓存矩阵
     */
    void image_filter_with_banned_area(const cv::Mat &banned_area, cv::Mat &image, cv::Mat &cache)
    {
        /// 排除固定遮挡物区域：将遮蔽区域置0
        cv::Mat &mask = cache;
        cv::compare(banned_area, 0, mask, cv::CMP_GT); // mask = (banned_area > 0) ? 255 : 0
        image.setTo(0, mask);                          // 将遮蔽区域置0
    }

    /**
     * @brief 图像预处理器
     *
     * @param image_input 输入图像
     * @param cache 图像矩阵缓存池
     * @param image_cache 缓存图像池
     * @param h_output 输出的h通道
     */

    // detect_features() 已废弃，功能已拆分到 ImageProcessor::image_pre_processer + image_callback 独立步骤
    /**
     * @brief 时序滤波（用于PID D项）
     * @details 对检测结果做时序平滑，避免单帧抖动导致D值剧烈波动
     * @param corners 输入角点
     * @param pose 输入位姿
     * @return 平滑后的位姿结果
     */
    void temporal_filter(const cv::Mat &corners, const cv::Mat &pose)
    {
        // TODO: 实现时序滤波（Kalman Filter 或滑动平均）
        // 需求：
        // 1. 存储上一帧的 corners 和 pose
        // 2. 计算当前帧与上一帧的差异
        // 3. 如果差异过大（突变），降低滤波权重或拒绝该结果
        // 4. 输出平滑后的位姿数据
    }
};

class FeaturesDetector
{
private:
    ThresholdConfig &config_;

public:
    FeaturesDetector(ThresholdConfig &config) : config_(config) {}

    struct LineSegment
    {
        cv::Point2f p1, p2;
        cv::Point2f mid;
        cv::Vec2f dir;
        float len;
        float angle;
    };

    // ==================== 公共线段聚类 ====================
    /**
     * @brief 线段聚类
     *
     * 根据角度和距离将输入线段分组
     *
     * @param[in] input_lines 输入的线段集合，每个线段为 cv::Vec4i(x1,y1,x2,y2)
     * @return 分组结果，每组是线段索引的集合
     *
     * @details
     * 聚类算法基于两个准则：
     * - 角度相容：两条线段的方向向量夹角小于 angle_thresh
     * - 距离相容：一条线段的端点到另一条线段的距离小于 dist_thresh
     *
     * 算法流程：
     * 1. 将 cv::Vec4i 转换为 LineSegment 结构
     * 2. 对所有线段两两比较，满足角度和距离准则的归入同一组
     * 3. 返回分组索引
     */
    std::vector<std::vector<size_t>> line_grouper(const std::vector<cv::Vec4i> &input_lines)
    {
        if (input_lines.empty())
            return {};

        // 1. 构建线段
        std::vector<LineSegment> segments;
        for (size_t i = 0; i < input_lines.size(); ++i)
        {
            const auto &line = input_lines[i];
            LineSegment seg;
            seg.p1 = cv::Point2f(line[0], line[1]);
            seg.p2 = cv::Point2f(line[2], line[3]);
            seg.mid = (seg.p1 + seg.p2) / 2.0f;
            cv::Point2f vec = seg.p2 - seg.p1;
            seg.len = cv::norm(vec);
            if (seg.len < 1e-6f)
                continue;
            seg.dir = cv::Vec2f(vec / seg.len);
            float dx = seg.p2.x - seg.p1.x;
            float dy = seg.p2.y - seg.p1.y;
            seg.angle = std::atan2(dy, dx) * 180.0f / CV_PI;
            if (seg.angle < 0)
                seg.angle += 180.0f;
            segments.push_back(seg);
        }
        if (segments.empty())
            return {};

        // 2. 聚类：角度+距离
        std::vector<bool> used(segments.size(), false);
        std::vector<std::vector<size_t>> clusters;
        float angle_thresh = config_.feature_config_.line_merge_angle_thresh_deg_;
        float dist_thresh = config_.feature_config_.line_merge_dist_thresh_;

        for (size_t i = 0; i < segments.size(); ++i)
        {
            if (used[i])
                continue;
            std::vector<size_t> cluster;
            cluster.push_back(i);
            used[i] = true;

            for (size_t j = 0; j < segments.size(); ++j)
            {
                if (used[j])
                    continue;
                bool compatible = false;
                for (size_t idx : cluster)
                {
                    const auto &seg_k = segments[idx];
                    const auto &seg_j = segments[j];
                    float cos_angle = seg_k.dir.dot(seg_j.dir);
                    cos_angle = std::max(-1.0f, std::min(1.0f, cos_angle));
                    float angle = std::acos(cos_angle) * 180.0f / CV_PI;
                    if (angle > 90.0f)
                        angle = 180.0f - angle;
                    if (angle > angle_thresh)
                        continue;
                    float d1 = std::abs((seg_k.p2 - seg_k.p1).cross(seg_k.p1 - seg_j.p1)) / seg_k.len;
                    float d2 = std::abs((seg_k.p2 - seg_k.p1).cross(seg_k.p1 - seg_j.p2)) / seg_k.len;
                    float d3 = std::abs((seg_j.p2 - seg_j.p1).cross(seg_j.p1 - seg_k.p1)) / seg_j.len;
                    float d4 = std::abs((seg_j.p2 - seg_j.p1).cross(seg_j.p1 - seg_k.p2)) / seg_j.len;
                    float min_dist = std::min({d1, d2, d3, d4});
                    if (min_dist < dist_thresh)
                    {
                        compatible = true;
                        break;
                    }
                }
                if (compatible)
                {
                    cluster.push_back(j);
                    used[j] = true;
                }
            }
            clusters.push_back(cluster);
        }
        return clusters;
    }

    // ==================== PCA 合并单组线段 ====================
    /**
     * @brief 使用 PCA 合并一组线段
     *
     * 将属于同一聚类分组的线段合并为一条线段
     *
     * @param[in] all_segments 所有线段的完整列表
     * @param[in] cluster 要合并的线段索引集合
     * @return 合并后的线段，起点和终点
     *
     * @details
     * 1. 收集该分组内所有线段的端点
     * 2. 计算均值中心
     * 3. 构建协方差矩阵并特征值分解
     * 4. 取最大特征值对应的特征向量作为主轴方向
     * 5. 投影所有点到主轴，取投影最小/最大点作为线段端点
     * 6. 如果合并后线段长度小于10像素，返回 (0,0)-(0,0)
     */
    std::pair<cv::Point2i, cv::Point2i> merge_with_pca(const std::vector<LineSegment> &all_segments,
                                                       const std::vector<size_t> &cluster)
    {
        std::vector<cv::Point2f> all_points;
        for (size_t idx : cluster)
        {
            all_points.push_back(all_segments[idx].p1);
            all_points.push_back(all_segments[idx].p2);
        }
        if (all_points.size() < 2)
            return {{0, 0}, {0, 0}};

        cv::Point2f mean(0, 0);
        for (size_t k = 0; k < all_points.size(); ++k)
            mean += all_points[k];
        mean /= static_cast<float>(all_points.size());
        std::vector<cv::Point2f> centered(all_points.size());
        for (size_t k = 0; k < all_points.size(); ++k)
            centered[k] = all_points[k] - mean;

        cv::Mat centered_mat(centered.size(), 2, CV_32F);
        for (size_t k = 0; k < all_points.size(); ++k)
        {
            centered_mat.at<float>(k, 0) = centered[k].x;
            centered_mat.at<float>(k, 1) = centered[k].y;
        }
        cv::Mat cov = centered_mat.t() * centered_mat / static_cast<float>(all_points.size());
        cv::Mat eigenvalues, eigenvectors;
        cv::eigen(cov, eigenvalues, eigenvectors);

        int max_eig_idx;
        cv::minMaxIdx(eigenvalues, nullptr, nullptr, nullptr, &max_eig_idx);
        cv::Vec2f principal_axis(eigenvectors.at<float>(max_eig_idx, 0), eigenvectors.at<float>(max_eig_idx, 1));

        std::vector<float> proj(all_points.size());
        for (size_t k = 0; k < all_points.size(); ++k)
            proj[k] = centered[k].dot(principal_axis);

        size_t idx_min = std::min_element(proj.begin(), proj.end()) - proj.begin();
        size_t idx_max = std::max_element(proj.begin(), proj.end()) - proj.begin();

        if (cv::norm(all_points[idx_max] - all_points[idx_min]) > 10.0f)
            return {cv::Point2i(all_points[idx_min]), cv::Point2i(all_points[idx_max])};
        return {{0, 0}, {0, 0}};
    }

    // ==================== 辅助函数 ====================
    /**
     * @brief 计算线段角度
     * @param[in] p1 起点
     * @param[in] p2 终点
     * @return 角度值 [0, 180) 度
     */
    inline float line_angle(const cv::Point2i &p1, const cv::Point2i &p2)
    {
        float dx = p2.x - p1.x;
        float dy = p2.y - p1.y;
        float angle = std::atan2(dy, dx) * 180.0f / CV_PI;
        return (angle < 0) ? angle + 180.0f : angle;
    }

    // ==================== group_with_pca ====================
    /**
     * @brief 主方法：基于 PCA 的线段分组器
     *
     * 用于四边形检测的主方法，结合聚类和 PCA 合并
     *
     * @param[in] input_lines 霍夫变换检测到的原始线段集合
     * @return 合并后的线段集合
     *
     * @details
     * 完整流程：
     * 1. 调用 line_grouper 对线段进行角度+距离聚类
     * 2. 对每个聚类分组调用 merge_with_pca 进行 PCA 合并
     * 3. 过滤掉线段数 < 2 的组（认为是噪声）
     * 4. 按角度分桶（容差由 parallel_angle_tolerance_deg 控制）
     * 5. 同一桶内如果有多条线，再次调用 line_grouper 合并
     * 6. 返回最终的线段集合
     *
     * @note 适用于四边形等只有两个主要方向的几何体
     */
    std::vector<std::pair<cv::Point2i, cv::Point2i>> group_with_pca(const std::vector<cv::Vec4i> &input_lines)
    {
        auto clusters = line_grouper(input_lines);
        if (clusters.empty())
            return {};

        // 构建线段列表（用于后续查找）
        std::vector<LineSegment> all_segments;
        for (const auto &line : input_lines)
        {
            LineSegment seg;
            seg.p1 = cv::Point2f(line[0], line[1]);
            seg.p2 = cv::Point2f(line[2], line[3]);
            seg.mid = (seg.p1 + seg.p2) / 2.0f;
            cv::Point2f vec = seg.p2 - seg.p1;
            seg.len = cv::norm(vec);
            if (seg.len < 1e-6f)
                continue;
            seg.dir = cv::Vec2f(vec / seg.len);
            float dx = seg.p2.x - seg.p1.x;
            float dy = seg.p2.y - seg.p1.y;
            seg.angle = std::atan2(dy, dx) * 180.0f / CV_PI;
            if (seg.angle < 0)
                seg.angle += 180.0f;
            all_segments.push_back(seg);
        }

        // 过滤：保留线段数 >= 2 的组
        std::vector<std::pair<cv::Point2i, cv::Point2i>> merged_lines;
        for (const auto &cluster : clusters)
        {
            if (cluster.size() < 2)
                continue;
            auto merged = merge_with_pca(all_segments, cluster);
            if (merged.first.x != 0 || merged.first.y != 0)
                merged_lines.push_back(merged);
        }

        if (merged_lines.size() < 2)
            return {};

        // 按角度分桶
        std::map<float, std::vector<std::pair<cv::Point2i, cv::Point2i>>> angle_buckets;
        float tol = config_.feature_config_.parallel_angle_tolerance_deg_;
        for (const auto &line : merged_lines)
        {
            float angle = line_angle(line.first, line.second);
            float bucket_key = std::round(angle / tol) * tol;
            angle_buckets[bucket_key].push_back(line);
        }

        // 合并同一桶内的线段（可能刚才聚类不够充分）
        std::vector<std::pair<cv::Point2i, cv::Point2i>> final_lines;
        for (auto &bucket : angle_buckets)
        {
            if (bucket.second.size() == 1)
            {
                final_lines.push_back(bucket.second[0]);
            }
            else
            {
                // 同一桶内多条线，再做一次合并
                std::vector<cv::Vec4i> bucket_lines;
                for (const auto &l : bucket.second)
                    bucket_lines.push_back(cv::Vec4i(l.first.x, l.first.y, l.second.x, l.second.y));
                auto sub_clusters = line_grouper(bucket_lines);
                for (const auto &sub_cluster : sub_clusters)
                {
                    if (sub_cluster.size() >= 2)
                    {
                        std::vector<size_t> seg_indices;
                        for (size_t idx : sub_cluster)
                            seg_indices.push_back(idx);
                        auto merged = merge_with_pca(all_segments, seg_indices);
                        if (merged.first.x != 0 || merged.first.y != 0)
                            final_lines.push_back(merged);
                    }
                }
            }
        }

        return final_lines;
    }

    // ==================== group_with_ransac ====================
    /**
     * @brief 备选方法：基于 RANSAC 的线段分组器
     *
     * 当 group_with_pca 检测失败时的备选方法
     *
     * @param[in] input_lines 霍夫变换检测到的原始线段集合
     * @param[in] max_iterations 最大迭代次数，默认100
     * @param[in] inlier_threshold 内点距离阈值（像素），默认5.0
     * @param[in] inlier_ratio_required 需要的内点比例，默认0.5（未使用）
     * @return 拟合出的线段集合，最多4条
     *
     * @details
     * RANSAC 算法流程（迭代 num_lines_to_find=4 次）：
     * 1. 收集所有线段的端点
     * 2. 每次迭代随机选2个点拟合直线 ax+by+c=0
     * 3. 计算所有其他点到该直线的距离
     * 4. 距离 < inlier_threshold 的点为内点
     * 5. 记录内点最多的直线
     * 6. 从剩余点中移除该直线的内点，重复上述过程
     * 7. 返回找到的直线集合
     *
     * @note 适用于图像有噪声或目标部分残缺的情况
     * @warning 由于使用随机采样，每次结果可能略有不同
     */
    std::vector<std::pair<cv::Point2i, cv::Point2i>> group_with_ransac(const std::vector<cv::Vec4i> &input_lines,
                                                                       int max_iterations = -1,
                                                                       float inlier_threshold = -1.0f,
                                                                       float inlier_ratio_required = 0.5f)
    {
        if (input_lines.empty())
            return {};

        int max_iter = (max_iterations < 0) ? config_.ransac_config_.max_iterations_ : max_iterations;
        float inlier_thresh = (inlier_threshold < 0) ? config_.ransac_config_.inlier_threshold_ : inlier_threshold;
        float ratio_required = (inlier_ratio_required < 0) ? config_.ransac_config_.inlier_ratio_required_ : inlier_ratio_required;

        // 收集所有端点
        std::vector<cv::Point2f> points;
        for (const auto &line : input_lines)
        {
            points.push_back(cv::Point2f(line[0], line[1]));
            points.push_back(cv::Point2f(line[2], line[3]));
        }
        if (points.size() < 4)
            return {};

        std::vector<std::pair<cv::Point2i, cv::Point2i>> best_lines;
        int num_lines_to_find = 4;

        for (int line_idx = 0; line_idx < num_lines_to_find; ++line_idx)
        {
            std::vector<cv::Point2f> inliers_best;
            cv::Vec4f best_line;

            for (int iter = 0; iter < max_iter; ++iter)
            {
                // 随机选2个点
                int idx1 = rand() % points.size();
                int idx2 = rand() % points.size();
                while (idx2 == idx1)
                    idx2 = rand() % points.size();

                // 拟合直线 (ax + by + c = 0)
                float x1 = points[idx1].x, y1 = points[idx1].y;
                float x2 = points[idx2].x, y2 = points[idx2].y;
                float a = y2 - y1;
                float b = x1 - x2;
                float c = x2 * y1 - x1 * y2;
                float norm = std::sqrt(a * a + b * b);
                if (norm < 1e-6f)
                    continue;
                a /= norm;
                b /= norm;
                c /= norm;

                // 计算内点
                std::vector<cv::Point2f> inliers;
                for (const auto &pt : points)
                {
                    float dist = std::abs(a * pt.x + b * pt.y + c);
                    if (dist < inlier_thresh)
                        inliers.push_back(pt);
                }

                if (inliers.size() > inliers_best.size())
                {
                    inliers_best = inliers;
                    best_line = cv::Vec4f(a, b, c, 0);
                }
            }

            if (inliers_best.size() < 2)
                continue;

            // 质量门控：内点比例不足则停止找更多线
            float observed_ratio = static_cast<float>(inliers_best.size()) / points.size();
            if (observed_ratio < ratio_required)
                break;

            // 用所有内点重新拟合直线
            float sum_x = 0, sum_y = 0;
            for (const auto &pt : inliers_best)
            {
                sum_x += pt.x;
                sum_y += pt.y;
            }
            cv::Point2f center(sum_x / inliers_best.size(), sum_y / inliers_best.size());

            // 找最远的两个点作为线的端点
            float max_dist1 = 0, max_dist2 = 0;
            cv::Point2f p1 = center, p2 = center;
            for (const auto &pt : inliers_best)
            {
                float d = cv::norm(pt - center);
                if (d > max_dist1)
                {
                    max_dist2 = max_dist1;
                    p2 = p1;
                    max_dist1 = d;
                    p1 = pt;
                }
                else if (d > max_dist2)
                {
                    max_dist2 = d;
                    p2 = pt;
                }
            }

            best_lines.push_back({cv::Point2i(p1), cv::Point2i(p2)});

            // 从points中移除这些内点
            std::vector<cv::Point2f> remaining;
            for (const auto &pt : points)
            {
                bool is_inlier = false;
                for (const auto &inlier : inliers_best)
                {
                    if (cv::norm(pt - inlier) < 1.0f)
                    {
                        is_inlier = true;
                        break;
                    }
                }
                if (!is_inlier)
                    remaining.push_back(pt);
            }
            points = remaining;
            if (points.size() < 4)
                break;
        }

        return best_lines;
    }

    // ==================== 线段掩膜过滤 ====================
    /**
     * @brief 过滤被掩膜遮挡的线段
     *
     * 过滤掉落入掩膜区域比例过高的线段
     *
     * @param[in] input_lines 输入的线段集合
     * @param[in] mask 掩膜图像（非0区域为需要过滤的区域）
     * @param[in] ratio_threshold 线段在掩膜内的比例阈值，超过此值则丢弃该线段
     * @return 过滤后的线段集合
     *
     * @details
     * 算法流程：
     * 1. 遍历每条线段
     * 2. 在线段上按1像素间隔采样
     * 3. 统计落入掩膜区域（mask>0）的采样点数量
     * 4. 计算线段在掩膜内的比例 = 掩膜内点数 / 线段总长度
     * 5. 如果比例 <= ratio_threshold，保留该线段；否则丢弃
     *
     * @note 用于排除固定遮挡物区域的线段
     */
    std::vector<cv::Vec4i> filter_lines_by_mask(const std::vector<cv::Vec4i> &input_lines,
                                                const cv::Mat &mask,
                                                float ratio_threshold)
    {
        if (input_lines.empty() || mask.empty())
            return input_lines;

        std::vector<cv::Vec4i> filtered;
        for (const auto &line : input_lines)
        {
            int x1 = line[0], y1 = line[1], x2 = line[2], y2 = line[3];
            float length = std::hypot(x2 - x1, y2 - y1);
            if (length < 1.0f)
                continue;

            int max_len = static_cast<int>(length);
            std::vector<int> xs(max_len), ys(max_len);
            for (int i = 0; i < max_len; ++i)
            {
                xs[i] = static_cast<int>(x1 + (x2 - x1) * i / max_len);
                ys[i] = static_cast<int>(y1 + (y2 - y1) * i / max_len);
            }

            for (auto &x : xs)
                x = std::max(0, std::min(x, mask.cols - 1));
            for (auto &y : ys)
                y = std::max(0, std::min(y, mask.rows - 1));

            int inside_count = 0;
            for (int i = 0; i < max_len; ++i)
            {
                if (mask.at<uchar>(ys[i], xs[i]) > 0)
                    inside_count++;
            }

            float ratio = static_cast<float>(inside_count) / length;
            if (ratio <= ratio_threshold)
                filtered.push_back(line);
        }
        return filtered;
    }

    // ==================== compute_quadrilateral_corners ====================
    /**
     * @brief 从合并线段计算四边形角点
     *
     * 将线段按角度分水平/垂直两组，找最外侧两条线，求4个交点，排序后返回
     *
     * @param[in] merged_lines group_with_pca 输出的合并线段
     * @param[in] angle_tol_deg 平行角度容差（度）
     * @return 4个角点，如果检测失败返回 std::nullopt
     */
    std::optional<std::vector<cv::Point2f>> compute_quadrilateral_corners(
        const std::vector<std::pair<cv::Point2i, cv::Point2i>> &merged_lines,
        float angle_tol_deg)
    {
        if (merged_lines.size() < 4)
            return std::nullopt;

        // 按角度分组：水平 (0±tol 或 180±tol)，垂直 (90±tol)
        std::vector<size_t> horz_idx, vert_idx;
        for (size_t i = 0; i < merged_lines.size(); ++i)
        {
            float ang = line_angle(merged_lines[i].first, merged_lines[i].second);
            if (ang < angle_tol_deg || ang > 180.0f - angle_tol_deg)
                horz_idx.push_back(i);
            else if (ang > 90.0f - angle_tol_deg && ang < 90.0f + angle_tol_deg)
                vert_idx.push_back(i);
        }
        if (horz_idx.size() < 2 || vert_idx.size() < 2)
            return std::nullopt;

        // 找水平组最外侧两条线
        auto find_outermost = [&](const std::vector<size_t> &indices,
                                   std::pair<cv::Point2i, cv::Point2i> &out1,
                                   std::pair<cv::Point2i, cv::Point2i> &out2) {
            if (indices.size() < 2)
                return false;
            // 计算平均角度
            float sum_ang = 0;
            for (auto idx : indices)
            {
                float a = line_angle(merged_lines[idx].first, merged_lines[idx].second);
                sum_ang += a;
            }
            float main_angle = sum_ang / indices.size();
            float rad = main_angle * CV_PI / 180.0f;
            cv::Vec2f dir_vec(std::cos(rad), std::sin(rad));
            cv::Vec2f perp_vec(-dir_vec[1], dir_vec[0]);

            std::vector<float> proj_vals;
            for (auto idx : indices)
            {
                cv::Point2f mid((merged_lines[idx].first.x + merged_lines[idx].second.x) / 2.0f,
                                (merged_lines[idx].first.y + merged_lines[idx].second.y) / 2.0f);
                proj_vals.push_back(mid.dot(perp_vec));
            }
            auto min_it = std::min_element(proj_vals.begin(), proj_vals.end());
            auto max_it = std::max_element(proj_vals.begin(), proj_vals.end());
            out1 = merged_lines[indices[min_it - proj_vals.begin()]];
            out2 = merged_lines[indices[max_it - proj_vals.begin()]];
            return true;
        };

        std::pair<cv::Point2i, cv::Point2i> h1, h2, v1, v2;
        if (!find_outermost(horz_idx, h1, h2) || !find_outermost(vert_idx, v1, v2))
            return std::nullopt;

        // 求4个交点
        std::vector<cv::Point2f> corners;
        std::pair<cv::Point2i, cv::Point2i> horz_lines[2] = {h1, h2};
        std::pair<cv::Point2i, cv::Point2i> vert_lines[2] = {v1, v2};
        for (int hi = 0; hi < 2; ++hi)
        {
            for (int vi = 0; vi < 2; ++vi)
            {
                auto pt = line_intersection(horz_lines[hi].first, horz_lines[hi].second,
                                            vert_lines[vi].first, vert_lines[vi].second);
                if (pt)
                    corners.push_back(cv::Point2f(pt->x, pt->y));
            }
        }
        if (corners.size() != 4)
            return std::nullopt;

        // 按角度排序（绕中心顺时针）
        cv::Point2f center(0, 0);
        for (const auto &c : corners)
            center += c;
        center /= 4.0f;

        std::sort(corners.begin(), corners.end(), [&](const cv::Point2f &a, const cv::Point2f &b) {
            return std::atan2(a.y - center.y, a.x - center.x) <
                   std::atan2(b.y - center.y, b.x - center.x);
        });

        return corners;
    }

    // ==================== line_filter_with_banned_area ====================
    /**
     * @brief 过滤被禁止区域遮挡的线段
     *
     * 调用 filter_lines_by_mask 过滤被禁止区域遮挡的线段
     *
     * @param[in] inside_banned_area_ratio_threshold 线段在禁止区域内的比例阈值
     * @param[in] input_lines 输入的线段集合
     * @param[out] output_lines 输出的线段集合
     * @param[in] banned_area 禁止区域掩膜（非0区域为需要排除的区域）
     */
    void line_filter_with_banned_area(double inside_banned_area_ratio_threshold,
                                      const std::vector<cv::Vec4i> &input_lines,
                                      std::vector<cv::Vec4i> &output_lines,
                                      const cv::Mat &banned_area)
    {
        output_lines = filter_lines_by_mask(input_lines, banned_area,
                                            static_cast<float>(inside_banned_area_ratio_threshold));
    }
};

namespace kfs_locater
{

KfsLocator::KfsLocator(const rclcpp::NodeOptions &options) : Node("kfs_locator", options)
{
    this->declare_parameter("yaml_config_path", wuer_config::config_path("kfs_locater.yaml"));
    std::string yaml_path = this->get_parameter("yaml_config_path").as_string();
    config_.load_from_yaml(yaml_path);

    image_processor_ = std::make_unique<ImageProcessor>(config_);
    features_detector_ = std::make_unique<FeaturesDetector>(config_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    namespace topic = interfaces_vis::constants::topic;
    namespace service = interfaces_vis::constants::service;

    // ========== 直接读取 /dev/cam_2k 摄像头 ==========
    std::string camera_device = "/dev/cam_2k";
    RCLCPP_INFO(this->get_logger(), "Opening camera: %s", camera_device.c_str());
    cap_.open(camera_device, cv::CAP_V4L2);
    if (!cap_.isOpened())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open camera: %s", camera_device.c_str());
        return;
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, config_.camera_config_.camera_width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.camera_config_.camera_height_);
    cap_.set(cv::CAP_PROP_FPS, config_.camera_config_.camera_fps_);
    RCLCPP_INFO(this->get_logger(), "Camera opened: %dx%d @ %d FPS",
                config_.camera_config_.camera_width_,
                config_.camera_config_.camera_height_,
                config_.camera_config_.camera_fps_);

    // 直接使用 YAML 中的内参（跳过 camera_info 验证）
    camera_info_verified_ = true;
    state_ = State::RUNNING;
    RCLCPP_INFO(this->get_logger(), "Using intrinsics from YAML: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                config_.pose_config_.fx_, config_.pose_config_.fy_,
                config_.pose_config_.cx_, config_.pose_config_.cy_);

    // 启动处理线程
    processing_thread_ = std::thread(&KfsLocator::processing_loop, this);
    RCLCPP_INFO(this->get_logger(), "Processing thread started");

    // ========== 原始 ROS 订阅方式（保留为注释） ==========
    // cam_image_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
    //     topic::CAM_2K_IMAGE, 10, [this](sensor_msgs::msg::Image::ConstSharedPtr msg)
    //     { image_callback(msg); });
    //
    // cam_info_subscription_ = this->create_subscription<interfaces_vis::msg::CamInfo>(
    //     topic::CAM_2K_CAMERA_INFO, 10, [this](const interfaces_vis::msg::CamInfo::SharedPtr msg) {
    //         camera_info_callback(msg);
    //     });

    debug_image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
        topic::KFS_LOCATER_DEBUG_IMAGE, 10);
    error_client_ = this->create_client<interfaces_vis::srv::ErrorHandle>(
        service::ERROR_HANDLE);
}

KfsLocator::~KfsLocator()
{
    running_ = false;
    if (processing_thread_.joinable())
    {
        processing_thread_.join();
    }
    if (cap_.isOpened())
    {
        cap_.release();
    }
}

void KfsLocator::processing_loop()
{
    RCLCPP_INFO(this->get_logger(), "Processing loop started, reading from /dev/cam_2k");

    while (running_ && rclcpp::ok())
    {
        cv::Mat frame;
        if (!cap_.read(frame) || frame.empty())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        try
        {
            if (!first_frame_received_)
            {
                config_.camera_config_.camera_width_ = frame.cols;
                config_.camera_config_.camera_height_ = frame.rows;
                first_frame_received_ = true;
                RCLCPP_INFO(this->get_logger(), "Image resolution: %dx%d", frame.cols, frame.rows);
            }

            std::vector<cv::Mat> cache(6);
            cv::Mat h_output;
            image_processor_->image_pre_processer(frame, cache, h_output,
                                                  cv::Mat::zeros(frame.size(), CV_8UC1), true);

            int low = config_.hsv_config_.red_low_threshold_;
            int high = config_.hsv_config_.red_high_threshold_;
            cv::Mat binary_filled;
            if (config_.mask_config_.use_advanced_segmentation_)
            {
                int mid = (low + high) / 2;
                cv::Mat body_mask;
                cv::inRange(h_output, mid - 5, mid + 5, body_mask);
                cv::Mat kernel = cv::getStructuringElement(
                    cv::MORPH_ELLIPSE,
                    cv::Size(config_.mask_config_.morph_close_kernel_size_,
                             config_.mask_config_.morph_close_kernel_size_));
                cv::morphologyEx(body_mask, binary_filled, cv::MORPH_CLOSE, kernel);
            }

            cv::Mat edges;
            cv::Canny(binary_filled, edges,
                      config_.feature_config_.canny_low_threshold_,
                      config_.feature_config_.canny_high_threshold_);

            std::vector<cv::Vec4i> lines;
            cv::HoughLinesP(edges, lines, 1.0f, static_cast<float>(CV_PI / 180),
                            config_.feature_config_.hough_lines_threshold_,
                            config_.feature_config_.hough_lines_min_line_length_,
                            config_.feature_config_.hough_lines_max_line_gap_);

            auto merged_lines = features_detector_->group_with_pca(lines);
            if (merged_lines.empty())
            {
                merged_lines = features_detector_->group_with_ransac(lines);
            }

            // 四边形角点 + PnP 位姿估计
            bool pose_valid = false;
            cv::Vec3f tvec;
            cv::Vec3f euler_deg;
            std::vector<cv::Point2f> corners;

            if (!merged_lines.empty())
            {
                auto corners_opt = features_detector_->compute_quadrilateral_corners(
                    merged_lines, config_.feature_config_.parallel_angle_tolerance_deg_);

                if (corners_opt.has_value())
                {
                    corners = corners_opt.value();
                    pose_valid = estimate_pose_pnp(corners, tvec, euler_deg);
                }
            }

            // 广播 TF
            if (pose_valid)
            {
                geometry_msgs::msg::TransformStamped tf_msg;
                tf_msg.header.stamp = this->get_clock()->now();
                tf_msg.header.frame_id = "camera_link";
                tf_msg.child_frame_id = "target_frame";
                tf_msg.transform.translation.x = tvec[0] / 1000.0;
                tf_msg.transform.translation.y = tvec[1] / 1000.0;
                tf_msg.transform.translation.z = tvec[2] / 1000.0;

                float half_yaw = euler_deg[2] * CV_PI / 360.0f;
                float half_pitch = euler_deg[1] * CV_PI / 360.0f;
                float half_roll = euler_deg[0] * CV_PI / 360.0f;
                float cy = std::cos(half_yaw), sy = std::sin(half_yaw);
                float cp = std::cos(half_pitch), sp = std::sin(half_pitch);
                float cr = std::cos(half_roll), sr = std::sin(half_roll);
                tf_msg.transform.rotation.w = cr * cp * cy + sr * sp * sy;
                tf_msg.transform.rotation.x = sr * cp * cy - cr * sp * sy;
                tf_msg.transform.rotation.y = cr * sp * cy + sr * cp * sy;
                tf_msg.transform.rotation.z = cr * cp * sy - sr * sp * cy;

                tf_broadcaster_->sendTransform(tf_msg);
            }

            // 可视化
            cv::Mat vis_img;
            try
            {
                vis_img = build_visualization(frame, merged_lines, corners, pose_valid, tvec, euler_deg);
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(this->get_logger(), "Visualization failed: %s, falling back to raw frame", e.what());
                vis_img = frame.clone();
            }
            catch (...)
            {
                RCLCPP_WARN(this->get_logger(), "Visualization failed with unknown error");
                vis_img = frame.clone();
            }

            auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", vis_img).toImageMsg();
            debug_msg->header.stamp = this->get_clock()->now();
            debug_image_publisher_->publish(*debug_msg);

            cv::imshow("kfs_locater", vis_img);
            cv::waitKey(1);

            blank_image_count_ = 0;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Processing error: %s", e.what());
        }
    }

    RCLCPP_INFO(this->get_logger(), "Processing loop stopped");
}

void KfsLocator::handle_error(int8_t error_code)
{
    if (!error_client_->wait_for_service(std::chrono::seconds(1)))
    {
        RCLCPP_WARN(this->get_logger(), "/error_handle service unavailable, dropping error %d", error_code);
        return;
    }
    auto request = std::make_shared<interfaces_vis::srv::ErrorHandle::Request>();
    request->error_node = NODE_KFS_LOCATER;
    request->error_code = error_code;
    error_client_->async_send_request(request);
}

void KfsLocator::camera_info_callback(const interfaces_vis::msg::CamInfo::SharedPtr msg)
{
    float fx = msg->fx;
    float fy = msg->fy;
    float cx = msg->cx;
    float cy = msg->cy;

    if (fx <= 0.0f || fy <= 0.0f || cx <= 0.0f || cy <= 0.0f)
    {
        camera_info_valid_count_ = 0;
        return;
    }

    if (!camera_info_verified_ ||
        (std::abs(fx - last_fx_) < 1.0f && std::abs(fy - last_fy_) < 1.0f &&
         std::abs(cx - last_cx_) < 1.0f && std::abs(cy - last_cy_) < 1.0f))
    {
        last_fx_ = fx;
        last_fy_ = fy;
        last_cx_ = cx;
        last_cy_ = cy;
        camera_info_valid_count_++;

        if (camera_info_valid_count_ >= 3)
        {
            config_.pose_config_.set_intrinsics(fx, fy, cx, cy);
            camera_info_verified_ = true;
            RCLCPP_INFO(this->get_logger(), "Camera intrinsics verified: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                        fx, fy, cx, cy);
        }
    }
    else
    {
        camera_info_valid_count_ = 1;
        last_fx_ = fx;
        last_fy_ = fy;
        last_cx_ = cx;
        last_cy_ = cy;
    }
}

void KfsLocator::image_callback(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    if (!camera_info_verified_)
    {
        return;
    }

    if (state_ == State::WAITING_CAMERA_INFO)
    {
        state_ = State::RUNNING;
    }

    try
    {
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat frame = cv_ptr->image;

        if (!first_frame_received_)
        {
            config_.camera_config_.camera_width_ = frame.cols;
            config_.camera_config_.camera_height_ = frame.rows;
            first_frame_received_ = true;
            RCLCPP_INFO(this->get_logger(), "Image resolution: %dx%d", frame.cols, frame.rows);
        }

        std::vector<cv::Mat> cache(6);
        cv::Mat h_output;
        image_processor_->image_pre_processer(frame, cache, h_output,
                                              cv::Mat::zeros(frame.size(), CV_8UC1), true);

        int low = config_.hsv_config_.red_low_threshold_;
        int high = config_.hsv_config_.red_high_threshold_;
        cv::Mat binary_filled;
        if (config_.mask_config_.use_advanced_segmentation_)
        {
            int mid = (low + high) / 2;
            cv::Mat body_mask;
            cv::inRange(h_output, mid - 5, mid + 5, body_mask);
            cv::Mat kernel = cv::getStructuringElement(
                cv::MORPH_ELLIPSE,
                cv::Size(config_.mask_config_.morph_close_kernel_size_,
                         config_.mask_config_.morph_close_kernel_size_));
            cv::morphologyEx(body_mask, binary_filled, cv::MORPH_CLOSE, kernel);
        }

        cv::Mat edges;
        cv::Canny(binary_filled, edges,
                  config_.feature_config_.canny_low_threshold_,
                  config_.feature_config_.canny_high_threshold_);

        std::vector<cv::Vec4i> lines;
        cv::HoughLinesP(edges, lines, 1.0f, static_cast<float>(CV_PI / 180),
                        config_.feature_config_.hough_lines_threshold_,
                        config_.feature_config_.hough_lines_min_line_length_,
                        config_.feature_config_.hough_lines_max_line_gap_);

        auto merged_lines = features_detector_->group_with_pca(lines);
        if (merged_lines.empty())
        {
            merged_lines = features_detector_->group_with_ransac(lines);
        }

        // 四边形角点 + PnP 位姿估计
        bool pose_valid = false;
        cv::Vec3f tvec;
        cv::Vec3f euler_deg;
        std::vector<cv::Point2f> corners;

        if (!merged_lines.empty())
        {
            auto corners_opt = features_detector_->compute_quadrilateral_corners(
                merged_lines, config_.feature_config_.parallel_angle_tolerance_deg_);

            if (corners_opt.has_value())
            {
                corners = corners_opt.value();
                pose_valid = estimate_pose_pnp(corners, tvec, euler_deg);
            }
        }

        // 广播 TF
        if (pose_valid)
        {
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = this->get_clock()->now();
            tf_msg.header.frame_id = "camera_link";
            tf_msg.child_frame_id = "target_frame";
            tf_msg.transform.translation.x = tvec[0] / 1000.0;
            tf_msg.transform.translation.y = tvec[1] / 1000.0;
            tf_msg.transform.translation.z = tvec[2] / 1000.0;

            // 欧拉角 → 四元数
            float half_yaw = euler_deg[2] * CV_PI / 360.0f;
            float half_pitch = euler_deg[1] * CV_PI / 360.0f;
            float half_roll = euler_deg[0] * CV_PI / 360.0f;
            float cy = std::cos(half_yaw), sy = std::sin(half_yaw);
            float cp = std::cos(half_pitch), sp = std::sin(half_pitch);
            float cr = std::cos(half_roll), sr = std::sin(half_roll);
            tf_msg.transform.rotation.w = cr * cp * cy + sr * sp * sy;
            tf_msg.transform.rotation.x = sr * cp * cy - cr * sp * sy;
            tf_msg.transform.rotation.y = cr * sp * cy + sr * cp * sy;
            tf_msg.transform.rotation.z = cr * cp * sy - sr * sp * cy;

            tf_broadcaster_->sendTransform(tf_msg);
        }

        // 可视化（隔离，不影响主流程）
        cv::Mat vis_img;
        try
        {
            vis_img = build_visualization(frame, merged_lines, corners, pose_valid, tvec, euler_deg);
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN(this->get_logger(), "Visualization failed: %s, falling back to raw frame", e.what());
            vis_img = frame.clone();
        }
        catch (...)
        {
            RCLCPP_WARN(this->get_logger(), "Visualization failed with unknown error");
            vis_img = frame.clone();
        }

        auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", vis_img).toImageMsg();
        debug_msg->header.stamp = this->get_clock()->now();
        debug_image_publisher_->publish(*debug_msg);

        // 直接弹出 OpenCV 窗口调试
        cv::imshow("kfs_locater", vis_img);
        cv::waitKey(1);

        blank_image_count_ = 0;
    }
    catch (const cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
}

bool KfsLocator::estimate_pose_pnp(const std::vector<cv::Point2f> &corners_2d,
                                   cv::Vec3f &tvec_out, cv::Vec3f &euler_deg_out)
{
    float fx = config_.pose_config_.fx_;
    float fy = config_.pose_config_.fy_;
    float cx = config_.pose_config_.cx_;
    float cy = config_.pose_config_.cy_;
    float L = config_.pose_config_.square_side_length_mm_;

    cv::Mat K = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    std::vector<cv::Point3f> obj_pts = {
        {0.0f, 0.0f, 0.0f}, {L, 0.0f, 0.0f}, {L, L, 0.0f}, {0.0f, L, 0.0f}};

    cv::Mat rvec, tvec;
    if (!cv::solvePnP(obj_pts, corners_2d, K, cv::noArray(), rvec, tvec, false))
        return false;

    cv::Mat R;
    cv::Rodrigues(rvec, R);

    // 中心点世界坐标 → 相机坐标系距离
    cv::Mat center_world = (cv::Mat_<double>(3, 1) << L / 2.0, L / 2.0, 0.0);
    cv::Mat center_cam = R * center_world + tvec;
    float distance = cv::norm(center_cam);

    // 欧拉角（ZYX）
    float sy = std::sqrt(R.at<double>(0, 0) * R.at<double>(0, 0) +
                         R.at<double>(1, 0) * R.at<double>(1, 0));
    float roll, pitch, yaw;
    if (sy > 1e-6)
    {
        roll = std::atan2(R.at<double>(2, 1), R.at<double>(2, 2));
        pitch = std::atan2(-R.at<double>(2, 0), sy);
        yaw = std::atan2(R.at<double>(1, 0), R.at<double>(0, 0));
    }
    else
    {
        roll = std::atan2(-R.at<double>(1, 2), R.at<double>(1, 1));
        pitch = std::atan2(-R.at<double>(2, 0), sy);
        yaw = 0;
    }

    tvec_out = cv::Vec3f(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    euler_deg_out = cv::Vec3f(roll * 180.0 / CV_PI, pitch * 180.0 / CV_PI, yaw * 180.0 / CV_PI);

    // 用中心距离覆盖 tvec.z（深度更准确）
    (void)distance;
    return true;
}

cv::Mat KfsLocator::build_visualization(const cv::Mat &frame,
                                         const std::vector<std::pair<cv::Point2i, cv::Point2i>> &merged_lines,
                                         const std::vector<cv::Point2f> &corners,
                                         bool pose_valid,
                                         const cv::Vec3f &tvec,
                                         const cv::Vec3f &euler_deg)
{
    cv::Mat vis = frame.clone();

    // 绘制合并后的线段（蓝色）
    for (const auto &line : merged_lines)
    {
        cv::line(vis, line.first, line.second, cv::Scalar(255, 0, 0), 3);
    }

    // 绘制四边形角点（黄色实心圆）
    if (corners.size() == 4)
    {
        for (const auto &pt : corners)
        {
            cv::circle(vis, cv::Point2i(static_cast<int>(pt.x), static_cast<int>(pt.y)),
                       6, cv::Scalar(0, 255, 255), -1);
        }

        // 绘制四边形轮廓（绿色连线）
        std::vector<cv::Point> contour;
        for (const auto &pt : corners)
            contour.push_back(cv::Point(static_cast<int>(pt.x), static_cast<int>(pt.y)));
        cv::polylines(vis, contour, true, cv::Scalar(0, 255, 0), 2);
    }

    // 显示位姿文本
    if (pose_valid)
    {
        float dist_mm = cv::norm(tvec);
        cv::putText(vis, cv::format("Dist: %.1f mm", dist_mm),
                    cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 255, 0), 2);
        cv::putText(vis, cv::format("R:%.1f P:%.1f Y:%.1f deg",
                                     euler_deg[0], euler_deg[1], euler_deg[2]),
                    cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 255, 0), 2);
    }
    else if (!merged_lines.empty())
    {
        cv::putText(vis, "No pose", cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);
    }

    return vis;
}

}  // namespace kfs_locater

RCLCPP_COMPONENTS_REGISTER_NODE(kfs_locater::KfsLocator)