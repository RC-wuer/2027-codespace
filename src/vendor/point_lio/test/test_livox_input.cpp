#include "preprocess.h"
#include <cmath>
#include <limits>
#include <stdexcept>

int main() {
    Preprocess pre;
    pre.N_SCANS = 4;
    pre.point_filter_num = 1;
    pre.blind = 0.5;
    auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
    for (int i = 0; i < 7; ++i) {
        livox_ros_driver2::msg::CustomPoint point;
        point.x = 1.f;
        point.line = 0;
        point.tag = 0x10;
        point.reflectivity = 42;
        point.offset_time = i * 10000000;  // real 10ms gaps must not be clamped
        msg->points.push_back(point);
    }
    msg->points[1].line = 4;
    msg->points[2].tag = 0x30;
    msg->points[3].x = 0.1f;
    msg->points[4].x = std::numeric_limits<float>::quiet_NaN();
    // Deliberately inconsistent metadata: actual vector bounds take precedence.
    msg->point_num = 100;
    PointCloudXYZI::Ptr out(new PointCloudXYZI());
    pre.process(msg, out);
    if (out->size() != 3 || out->points[0].curvature != 0.f ||
        std::fabs(out->points[1].curvature - 50.f) > 1.e-5f ||
        std::fabs(out->points[2].curvature - 60.f) > 1.e-5f || out->points[0].intensity != 42.f)
        throw std::runtime_error("CustomMsg filtering or ns->ms conversion failed");
    msg->points.clear();
    pre.process(msg, out);
    if (!out->empty()) throw std::runtime_error("Empty input retained previous scan");
    return 0;
}
