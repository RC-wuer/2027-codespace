// BR 2027 底盘上位机驱动（ROS 2 Humble，Ubuntu 22.04）
//
// 职责：把 /cmd_vel (geometry_msgs/Twist) 转成 BR 固件认的 10 字节速度帧，经 USB CDC 下发给底盘板，
//       并解析板子回的 5 字节应答，把链路状态发到 /diagnostics 方便排错。
//
// ===== 帧格式（与 BR 固件 User/uart7_protocol_receive.c:82 uart7_parse_frame 严格对应）=====
//   下发 10 字节：
//     [0] 0xAA   [1] 0x55
//     [2..3] int16 小端  vx  = linear.x / linear.y 方向量 × 1000
//     [4..5] int16 小端  vy  = 另一个水平方向量 × 1000
//     [6..7] int16 小端  vw  = 角速度 × 1000
//     [8] 0x0D   [9] 0x0A
//   固件解析：len 必须恰好 10、header 必须是 AA 55，否则整帧丢弃且不回复。
//   固件换算：pcctrl = raw / 1000.0f，再 ×200（vx/vy）、×80（vw）进底盘内部单位，
//             内部又夹到 ±300 → 报文线速度上限 1.5 m/s、角速度上限 3.75 rad/s。
//
//   应答 5 字节（固件 uart7_protocol_receive.c:111-119 组装）：
//     [0] 0x55  [1] 0xAA  [2] action_success（当前固件恒为 0）  [3] 0x0A  [4] 0x0D
//
// ===== 关键前提 =====
//   固件 APP/chassis.c:28 的 RUN_MODE 必须等于 MODE_PC，底盘才会跟上位机走；
//   RUN_MODE 是 MODE_RC / MODE_AUTO 时帧照样被解析、照样有应答，但底盘不动（AUTO 还会把速度清零）。
//
// ===== 轴向提醒 =====
//   固件 usb_vx_callback 内部把「报文 vx」写进 Chassis_Data_Receive.vy、「报文 vy」取负后写进 vx，
//   所以 ROS 的 linear.x 到了车体上并不等于车头方向。真车若方向不对，用 swap_xy / invert_x /
//   invert_y / invert_z 四个参数修正，不要改帧格式。

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "reply_protocol.hpp"

namespace chassis_driver_br
{
namespace
{

constexpr uint8_t kHead0 = 0xAA;
constexpr uint8_t kHead1 = 0x55;
constexpr uint8_t kTail0 = 0x0D;
constexpr uint8_t kTail1 = 0x0A;
constexpr uint8_t kReplyHead0 = 0x55;
constexpr uint8_t kReplyHead1 = 0xAA;
constexpr size_t kCmdFrameLen = 10;
constexpr size_t kReplyFrameLen = 5;
constexpr double kRawPerUnit = 1000.0;      // 固件：raw = 值 × 1000
constexpr int kMaxWriteRetry = 20;

// double → int16，先夹再四舍五入（避免 lround 溢出）
int16_t to_int16(double raw)
{
  if (raw > 32767.0) {
    raw = 32767.0;
  } else if (raw < -32768.0) {
    raw = -32768.0;
  }
  return static_cast<int16_t>(std::lround(raw));
}

// 小端写入 int16
void put_int16_le(uint8_t * dst, int16_t value)
{
  const uint16_t bits = static_cast<uint16_t>(value);
  dst[0] = static_cast<uint8_t>(bits & 0xFFu);
  dst[1] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
}

// baud_rate 参数 → termios 常量；USB CDC 下这些值其实不起作用，
// 但若现场用 USB 转串口小板接 UART，就靠它对准波特率。
speed_t to_speed_t(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}

}  // namespace

class ChassisDriverNode : public rclcpp::Node
{
public:
  ChassisDriverNode()
  : Node("chassis_driver")
  {
    // ---------------- 参数 ----------------
    device_ = declare_parameter<std::string>("device", "/dev/ttyACM0");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);
    cmd_timeout_s_ = declare_parameter<double>("cmd_timeout_s", 0.2);

    max_linear_x_ = declare_parameter<double>("max_linear_x_mps", 1.5);
    max_linear_y_ = declare_parameter<double>("max_linear_y_mps", 1.5);
    max_angular_z_ = declare_parameter<double>("max_angular_z_rps", 3.75);

    swap_xy_ = declare_parameter<bool>("swap_xy", false);
    invert_x_ = declare_parameter<bool>("invert_x", false);
    invert_y_ = declare_parameter<bool>("invert_y", false);
    invert_z_ = declare_parameter<bool>("invert_z", false);

    require_reply_ = declare_parameter<bool>("require_reply", false);
    reply_timeout_s_ = declare_parameter<double>("reply_timeout_s", 0.5);

    publish_tx_frame_ = declare_parameter<bool>("publish_tx_frame", true);
    dry_run_ = declare_parameter<bool>("dry_run", false);

    if (publish_rate_hz_ <= 0.0 || publish_rate_hz_ > 200.0) {
      throw std::invalid_argument("publish_rate_hz 必须在 (0, 200] 之间");
    }
    if (cmd_timeout_s_ <= 0.0) {
      throw std::invalid_argument("cmd_timeout_s 必须大于 0");
    }
    if (reply_timeout_s_ <= 0.0) {
      throw std::invalid_argument("reply_timeout_s 必须大于 0");
    }
    if (max_linear_x_ <= 0.0 || max_linear_y_ <= 0.0 || max_angular_z_ <= 0.0) {
      throw std::invalid_argument("速度限幅必须大于 0");
    }

    // ---------------- 接口 ----------------
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
          !std::isfinite(msg->angular.z))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "收到非有限值的 cmd_vel，已忽略");
          return;
        }
        cmd_.linear_x = msg->linear.x;
        cmd_.linear_y = msg->linear.y;
        cmd_.angular_z = msg->angular.z;
        have_cmd_ = true;
        last_cmd_time_ = std::chrono::steady_clock::now();
      });

    tx_frame_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>("/chassis_tx_frame", 10);
    reply_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>("/chassis_reply", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    // ---------------- 打开串口 ----------------
    if (!dry_run_) {
      try_open();
    } else {
      RCLCPP_INFO(get_logger(), "dry_run=true：不打开串口，只把 10 字节帧发到 /chassis_tx_frame");
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ChassisDriverNode::cycle, this));

    RCLCPP_INFO(
      get_logger(),
      "BR 底盘驱动已启动：设备 %s，%.1f Hz，帧格式 AA 55 | vx | vy | vw (int16 小端, ×1000) | 0D 0A，"
      "限幅 x=%.2f m/s y=%.2f m/s w=%.2f rad/s；固件必须处于 MODE_PC 才会动",
      device_.c_str(), publish_rate_hz_, max_linear_x_, max_linear_y_, max_angular_z_);
  }

  ~ChassisDriverNode() override
  {
    // 退出时补几帧 0，避免底盘带着最后一条指令继续跑
    for (int i = 0; i < 5 && fd_ >= 0; ++i) {
      const uint8_t frame[kCmdFrameLen] = {
        kHead0, kHead1, 0, 0, 0, 0, 0, 0, kTail0, kTail1};
      (void)write_all(frame, kCmdFrameLen);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    close_serial();
  }

private:
  struct Command
  {
    double linear_x{0.0};
    double linear_y{0.0};
    double angular_z{0.0};
  };

  // ---------------- 串口 ----------------
  void try_open()
  {
    if (dry_run_ || fd_ >= 0) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now < next_open_attempt_) {
      return;
    }
    next_open_attempt_ = now + std::chrono::seconds(1);

    fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "打开 %s 失败：%s（设备插好会自动重试）",
        device_.c_str(), std::strerror(errno));
      return;
    }

    termios tty{};
    if (::tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr 失败：%s", std::strerror(errno));
      close_serial();
      return;
    }
    ::cfmakeraw(&tty);
    const speed_t speed = to_speed_t(baud_rate_);
    ::cfsetispeed(&tty, speed);
    ::cfsetospeed(&tty, speed);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr 失败：%s", std::strerror(errno));
      close_serial();
      return;
    }
    ::tcflush(fd_, TCIOFLUSH);

    rx_buf_.clear();
    RCLCPP_INFO(get_logger(), "已打开 %s", device_.c_str());
  }

  void close_serial()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool write_all(const uint8_t * data, size_t len)
  {
    size_t sent = 0;
    int retry = 0;
    while (sent < len) {
      const ssize_t n = ::write(fd_, data + sent, len - sent);
      if (n > 0) {
        sent += static_cast<size_t>(n);
        retry = 0;
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        if (++retry > kMaxWriteRetry) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "串口写超时");
          return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "串口写失败：%s", std::strerror(errno));
      close_serial();
      return false;
    }
    return true;
  }

  void read_replies()
  {
    uint8_t tmp[64];
    for (int i = 0; i < 8; ++i) {
      const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
      if (n > 0) {
        rx_buf_.insert(rx_buf_.end(), tmp, tmp + n);
        continue;
      }
      if (n == 0) {
        break;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        break;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "串口读失败：%s", std::strerror(errno));
      close_serial();
      break;
    }
    parse_replies();
  }

  void parse_replies()
  {
    size_t pos = 0;
    while (rx_buf_.size() - pos >= kReplyFrameLen) {
      // 找应答帧头 55 AA（帧尾是 0A 0D，与帧头字节不冲突）
      if (rx_buf_[pos] != kReplyHead0 || rx_buf_[pos + 1] != kReplyHead1) {
        ++pos;
        ++bad_rx_bytes_;
        continue;
      }
      if (!is_reply_frame(rx_buf_.data() + pos, rx_buf_.size() - pos)) {
        ++pos;
        ++bad_rx_bytes_;
        continue;
      }
      const uint8_t success = rx_buf_[pos + 2];
      last_reply_success_ = success;
      last_reply_time_ = std::chrono::steady_clock::now();
      have_reply_ = true;
      ++rx_frames_;

      std_msgs::msg::UInt8MultiArray msg;
      msg.data.assign(rx_buf_.begin() + pos, rx_buf_.begin() + pos + kReplyFrameLen);
      reply_pub_->publish(msg);

      pos += kReplyFrameLen;
    }
    if (pos > 0) {
      rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + static_cast<std::ptrdiff_t>(pos));
    }
    if (rx_buf_.size() > 4096) {
      rx_buf_.clear();          // 垃圾数据太多，别无限涨
      ++bad_rx_bytes_;
    }
  }

  // ---------------- 主循环 ----------------
  void cycle()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!dry_run_ && fd_ < 0) {
      try_open();
    }

    const bool cmd_fresh = have_cmd_ &&
      (now - last_cmd_time_) < std::chrono::duration<double>(cmd_timeout_s_);
    const bool reply_fresh = have_reply_ &&
      (now - last_reply_time_) < std::chrono::duration<double>(reply_timeout_s_);

    // require_reply=true 时：应答超时就发 0（相当于一条额外的心脏线）
    const bool allowed = cmd_fresh && (!require_reply_ || reply_fresh);

    int16_t vx = 0;
    int16_t vy = 0;
    int16_t vw = 0;
    if (allowed) {
      encode(cmd_, vx, vy, vw);
    }

    if (!dry_run_ && fd_ >= 0) {
      send_frame(vx, vy, vw);
      read_replies();
    }

    if (publish_tx_frame_) {
      std_msgs::msg::UInt8MultiArray msg;
      msg.data = {kHead0, kHead1, 0, 0, 0, 0, 0, 0, kTail0, kTail1};
      put_int16_le(&msg.data[2], vx);
      put_int16_le(&msg.data[4], vy);
      put_int16_le(&msg.data[6], vw);
      tx_frame_pub_->publish(msg);
    }

    publish_diagnostics(now, cmd_fresh, reply_fresh);
  }

  void encode(const Command & cmd, int16_t & vx, int16_t & vy, int16_t & vw) const
  {
    double lx = cmd.linear_x;
    double ly = cmd.linear_y;
    double az = cmd.angular_z;

    if (swap_xy_) {
      std::swap(lx, ly);
    }
    if (invert_x_) {
      lx = -lx;
    }
    if (invert_y_) {
      ly = -ly;
    }
    if (invert_z_) {
      az = -az;
    }

    lx = std::clamp(lx, -max_linear_x_, max_linear_x_);
    ly = std::clamp(ly, -max_linear_y_, max_linear_y_);
    az = std::clamp(az, -max_angular_z_, max_angular_z_);

    vx = to_int16(lx * kRawPerUnit);
    vy = to_int16(ly * kRawPerUnit);
    vw = to_int16(az * kRawPerUnit);
  }

  void send_frame(int16_t vx, int16_t vy, int16_t vw)
  {
    uint8_t frame[kCmdFrameLen] = {kHead0, kHead1, 0, 0, 0, 0, 0, 0, kTail0, kTail1};
    put_int16_le(&frame[2], vx);
    put_int16_le(&frame[4], vy);
    put_int16_le(&frame[6], vw);
    if (write_all(frame, kCmdFrameLen)) {
      ++tx_frames_;
      last_tx_time_ = std::chrono::steady_clock::now();
    }
  }

  void publish_diagnostics(
    const std::chrono::steady_clock::time_point now, bool cmd_fresh, bool reply_fresh)
  {
    if (now - last_diag_time_ < std::chrono::seconds(1)) {
      return;
    }
    last_diag_time_ = now;

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "chassis_driver_BR/link";
    status.hardware_id = device_;

    const bool serial_ok = dry_run_ || fd_ >= 0;
    if (!serial_ok) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "串口未打开";
    } else if (!reply_fresh && have_reply_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "应答超时（板子可能复位或掉线）";
    } else if (!have_reply_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "还没收到过应答";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "链路正常";
    }

    auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };

    const double cmd_age_ms = have_cmd_
      ? std::chrono::duration<double, std::milli>(now - last_cmd_time_).count()
      : -1.0;
    const double reply_age_ms = have_reply_
      ? std::chrono::duration<double, std::milli>(now - last_reply_time_).count()
      : -1.0;

    add("device", device_);
    add("dry_run", dry_run_ ? "true" : "false");
    add("serial_open", (fd_ >= 0) ? "true" : "false");
    add("tx_frames", std::to_string(tx_frames_));
    add("rx_frames", std::to_string(rx_frames_));
    add("bad_rx_bytes", std::to_string(bad_rx_bytes_));
    add("cmd_fresh", cmd_fresh ? "true" : "false");
    add("cmd_age_ms", cmd_age_ms < 0.0 ? "n/a" : std::to_string(static_cast<int>(cmd_age_ms)));
    add("reply_fresh", reply_fresh ? "true" : "false");
    add(
      "reply_age_ms", reply_age_ms < 0.0 ? "n/a" : std::to_string(static_cast<int>(reply_age_ms)));
    add("last_reply_success", std::to_string(last_reply_success_));

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    array.status.push_back(status);
    diag_pub_->publish(array);
  }

  // ---------------- 状态 ----------------
  std::string device_;
  int baud_rate_{115200};
  double publish_rate_hz_{50.0};
  double cmd_timeout_s_{0.2};
  double max_linear_x_{1.5};
  double max_linear_y_{1.5};
  double max_angular_z_{3.75};
  bool swap_xy_{false};
  bool invert_x_{false};
  bool invert_y_{false};
  bool invert_z_{false};
  bool require_reply_{false};
  double reply_timeout_s_{0.5};
  bool publish_tx_frame_{true};
  bool dry_run_{false};

  int fd_{-1};
  std::vector<uint8_t> rx_buf_;

  Command cmd_;
  bool have_cmd_{false};
  bool have_reply_{false};
  std::chrono::steady_clock::time_point last_cmd_time_{};
  std::chrono::steady_clock::time_point last_reply_time_{};
  std::chrono::steady_clock::time_point last_tx_time_{};
  std::chrono::steady_clock::time_point last_diag_time_{};
  std::chrono::steady_clock::time_point next_open_attempt_{};

  uint64_t tx_frames_{0};
  uint64_t rx_frames_{0};
  uint64_t bad_rx_bytes_{0};
  uint8_t last_reply_success_{0};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr tx_frame_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr reply_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace chassis_driver_br

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<chassis_driver_br::ChassisDriverNode>();
    rclcpp::spin(node);
    node.reset();          // 先析构（补发 0 帧、关串口），再关掉 rclcpp
    rclcpp::shutdown();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("chassis_driver"), "启动失败：%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  return 0;
}
