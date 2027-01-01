// =============================================================================
// rtk_node.cpp — YXT-982V7 RTK 定位定向板卡 ROS 壳（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做串口收发 + topic 发布；NMEA 切行/checksum/字段
// 换算全在 nmea_core.hpp（纯逻辑，可 gtest）。
//
// 物理链路：UART1(TXD/RXD) 经 USB-TTL（CH340/CH9102）接 RK，/dev/cart_ttl_rtk。
//   - 2027-01-01 起：板卡为 TTL 电平，改用 USB-TTL 直连（全双工，无需 DTR 方向控制）。
//   - 常态：板卡主动推送 NMEA，驱动只收不发。
//   - 启动时：经 RXD 下发 LOG 命令配置输出语句（USB-TTL 全双工，直接写即可）。
//
// 输出 topic（交付给算法团队 / roto-algo 容器订阅）：
//   /sensor/rtk/fix    (sensor_msgs/NavSatFix)  经纬度/高程/协方差（标准 ROS 定位接口）
//   /sensor/rtk/geo    (robot_msgs/GeoLocation) 位置+双天线航向+地速+卫星数+HDOP（EKF 统一地理状态输入）
//   /sensor/rtk/status (robot_msgs/RtkStatus)   fix_quality/卫星数/HDOP/差分龄期/基站ID
//   /rtk/heading       (sensor_msgs/Imu)       双天线真航向(orientation.z=yaw)，保留供调试
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_rtk/nmea_core.hpp"

#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "robot_msgs/msg/rtk_status.hpp"
#include "robot_msgs/msg/geo_location.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;
using sensor_msgs::msg::Imu;
using robot_msgs::msg::RtkStatus;
using robot_msgs::msg::GeoLocation;
namespace core = driver_rtk::core;

static speed_t baud_to_speed(int baud) {
  switch (baud) {
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: return B0;
  }
}

class RtkNode : public rclcpp::Node {
 public:
  RtkNode() : Node("driver_rtk") {
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("serial_port", "/dev/cart_ttl_rtk");  // USB-TTL 直连
    this->declare_parameter("baud_rate", 115200);
    this->declare_parameter("frame_id", "rtk_link");
    this->declare_parameter("publish_hz", 10.0);
    this->declare_parameter("configure_on_startup", true);  // 启动下发 LOG 命令
    this->declare_parameter("read_hz", 20.0);                 // 串口读循环频率上限
    this->declare_parameter("use_dtr_direction", false);      // USB-TTL 全双工，默认关闭 DTR 方向控制

    frame_id_ = this->get_parameter("frame_id").as_string();

    pub_fix_ = this->create_publisher<NavSatFix>("/sensor/rtk/fix", 10);
    pub_geo_ = this->create_publisher<GeoLocation>("/sensor/rtk/geo", 10);
    pub_status_ = this->create_publisher<RtkStatus>("/sensor/rtk/status", 10);
    pub_head_ = this->create_publisher<Imu>("/rtk/heading", 10);  // 调试用，保留原 topic

    std::string err;
    if (!open_serial(&err)) {
      RCLCPP_ERROR(this->get_logger(), "rtk serial open FAILED: %s", err.c_str());
    } else {
      if (this->get_parameter("configure_on_startup").as_bool()) {
        SendLogConfig();
      }
      RCLCPP_INFO(this->get_logger(),
                  "driver_rtk started: port=%s baud=%ld frame=%s",
                  this->get_parameter("serial_port").as_string().c_str(),
                  (long)this->get_parameter("baud_rate").as_int(), frame_id_.c_str());
    }

    // 串口读取循环（独立线程，避免阻塞 ROS spin）
    running_.store(true);
    read_thread_ = std::thread(&RtkNode::ReadLoop, this);
  }

  ~RtkNode() override {
    running_.store(false);
    if (read_thread_.joinable()) read_thread_.join();
    close_serial();
  }

 private:
  // ---- 打开串口（115200 8N1 原始模式，复用 gps_master/imu 范式）----
  bool open_serial(std::string* err) {
    const std::string port = this->get_parameter("serial_port").as_string();
    const int baud = this->get_parameter("baud_rate").as_int();
    const speed_t speed = baud_to_speed(baud);
    if (speed == B0) {
      if (err) *err = "unsupported baudrate: " + std::to_string(baud);
      return false;
    }
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      if (err) *err = "open " + port + " failed: " + std::string(std::strerror(errno));
      return false;
    }
    struct termios tio {};
    tcgetattr(fd_, &tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tio.c_oflag &= ~OPOST;
    tio.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    tcsetattr(fd_, TCSANOW, &tio);
    tcflush(fd_, TCIOFLUSH);

    // DTR 方向控制：仅 RS485 转接时需要（USB-TTL 全双工不需要）
    use_dtr_ = this->get_parameter("use_dtr_direction").as_bool();
    if (use_dtr_) {
      set_dtr(true);  // 初始 DTR 高 = 接收方向
    }
    return true;
  }

  void close_serial() {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
  }

  void set_dtr(bool high) {
    if (fd_ < 0) return;
    unsigned long req = TIOCM_DTR;
    if (high) ioctl(fd_, TIOCMBIS, &req);
    else ioctl(fd_, TIOCMBIC, &req);
  }

  // ---- 启动下发 LOG 配置（Unicore 命令：GNGGA/GNRMC/GPHDT ONTIME 1）----
  void SendLogConfig() {
    // 命令行以 \r\n 结尾；配置输出频率 1Hz（可按 publish_hz 调）
    const std::vector<std::string> cmds = {
      "LOG COM1 GNGGA ONTIME 1",
      "LOG COM1 GNRMC ONTIME 1",
      "LOG COM1 GPHDT ONTIME 1",
    };
    for (const auto& c : cmds) {
      if (use_dtr_) {
        set_dtr(false);  // DTR 低 = 发送方向
        tcflush(fd_, TCIOFLUSH);
      }
      const std::string line = c + "\r\n";
      ssize_t nw = ::write(fd_, line.data(), line.size());
      if (nw != (ssize_t)line.size()) {
        RCLCPP_WARN(this->get_logger(), "rtk LOG write short: %zd/%zu", nw, line.size());
      }
      tcdrain(fd_);
      ::usleep(20000);  // 20ms 间隔，给板卡处理时间
      if (use_dtr_) {
        set_dtr(true);  // 切回接收方向
      }
    }
    RCLCPP_INFO(this->get_logger(), "rtk LOG config sent (GGA/RMC/HDT 1Hz)");
  }

  // ---- 串口读取线程 ----
  void ReadLoop() {
    char buf[512];
    while (running_.load()) {
      if (fd_ < 0) { ::usleep(200000); continue; }
      struct pollfd pfd {};
      pfd.fd = fd_;
      pfd.events = POLLIN;
      const int pr = ::poll(&pfd, 1, 100);  // 100ms 超时
      if (pr > 0 && (pfd.revents & POLLIN)) {
        const ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0) {
          auto lines = line_buf_.Feed(buf, static_cast<std::size_t>(n));
          for (const auto& ln : lines) HandleLine(ln);
        }
      }
    }
  }

  // ---- 处理一条完整 NMEA 句子 ----
  void HandleLine(const std::string& line) {
    if (!core::VerifyChecksum(line)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "rtk checksum mismatch: %s", line.c_str());
      return;
    }
    switch (core::RouteType(line)) {
      case core::SentenceType::kGga: {
        auto f = core::ParseGga(line);
        // 即使未定位（valid=false，lat/lon 空）也发布状态帧，让算法知道板卡在线
        PublishFix(f);
        break;
      }
      case core::SentenceType::kRmc: {
        auto m = core::ParseRmc(line);
        if (m.valid) {
          last_rmc_ = m;  // 供 PublishFix 填充 GeoLocation 的 speed/航迹向
          PublishHeading(m, last_heading_);
        }
        break;
      }
      case core::SentenceType::kHdt: {
        auto h = core::ParseHdt(line);
        if (h.valid) {
          last_heading_ = h;
          PublishHeading(last_rmc_, h);
        }
        break;
      }
      default: break;
    }
  }

  // ---- 发布 /rtk/fix (NavSatFix) + /rtk/status (RtkStatus) ----
  void PublishFix(const core::RtkFix& f) {
    const auto stamp = this->now();

    NavSatFix fix;
    fix.header.stamp = stamp;
    fix.header.frame_id = frame_id_;
    fix.status.service = NavSatStatus::SERVICE_GPS;
    switch (f.quality) {
      case core::FixQuality::kRtkFixed:
      case core::FixQuality::kRtkFloat:
      case core::FixQuality::kDgps:
        fix.status.status = NavSatStatus::STATUS_FIX;
        break;
      case core::FixQuality::kSingle:
        fix.status.status = NavSatStatus::STATUS_FIX;
        break;
      default:
        fix.status.status = NavSatStatus::STATUS_NO_FIX;
        break;
    }
    fix.latitude = f.latitude_deg;
    fix.longitude = f.longitude_deg;
    fix.altitude = f.altitude_m;
    // 协方差（RTK 固定解厘米级，按 HDOP 粗估）
    const double var = (f.hdop > 0.01f) ? (0.01 * f.hdop) : 0.01;
    fix.position_covariance[0] = var;
    fix.position_covariance[4] = var;
    fix.position_covariance[8] = var * 2.0;
    fix.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    pub_fix_->publish(fix);

    RtkStatus st;
    st.header.stamp = stamp;
    st.header.frame_id = frame_id_;
    st.fix_quality = static_cast<uint8_t>(f.quality);
    st.satellites = f.satellites;
    st.hdop = f.hdop;
    st.diff_age_sec = f.diff_age_sec;
    st.base_station_id = f.base_station_id;
    st.solution_ok = (f.quality != core::FixQuality::kInvalid);
    pub_status_->publish(st);

    // ---- 发布 /sensor/rtk/geo (GeoLocation)：EKF 统一地理状态输入 ----
    // 位置来自本帧 GGA；航向优先用双天线 HDT（last_heading_），回退 RMC 航迹向；速度来自 RMC。
    GeoLocation geo;
    geo.valid = (f.quality != core::FixQuality::kInvalid);
    geo.latitude = f.latitude_deg;
    geo.longitude = f.longitude_deg;
    geo.altitude_m = f.altitude_m;
    if (last_heading_.valid) {
      geo.heading_deg = last_heading_.heading_deg;
    } else if (last_rmc_.valid) {
      geo.heading_deg = last_rmc_.course_deg;
    }
    geo.speed_mps = last_rmc_.valid ? last_rmc_.speed_mps : 0.0f;
    geo.satellites = f.satellites;
    geo.hdop = f.hdop;
    geo.vdop = 0.0f;  // GGA 无 VDOP 字段，置 0（如需可后期解析 GST）
    pub_geo_->publish(geo);
  }

  // ---- 发布 /rtk/heading (Imu，orientation.z = yaw) ----
  void PublishHeading(const core::RmcMotion& /*m*/, const core::RtkHeading& h) {
    Imu imu;
    imu.header.stamp = this->now();
    imu.header.frame_id = frame_id_;
    // 双天线真航向：度 → 弧度（正北 0，顺时针）
    if (h.valid) {
      const double yaw = h.heading_deg * M_PI / 180.0;
      imu.orientation.z = sin(yaw / 2.0);
      imu.orientation.w = cos(yaw / 2.0);
    }
    // 速度不属 Imu 语义，但放 linear_acceleration 无意义；保持 0，
    // 速度（RMC）由调用方如需可另发——此处仅用 Imu 承载航向。
    pub_head_->publish(imu);
  }

  // ---- 状态 ----
  std::string frame_id_;
  int fd_{-1};
  bool use_dtr_{false};
  std::atomic<bool> running_{false};
  std::thread read_thread_;
  core::NmeaLineBuffer line_buf_;
  core::RmcMotion last_rmc_;
  core::RtkHeading last_heading_;

  rclcpp::Publisher<NavSatFix>::SharedPtr pub_fix_;
  rclcpp::Publisher<GeoLocation>::SharedPtr pub_geo_;
  rclcpp::Publisher<Imu>::SharedPtr pub_head_;
  rclcpp::Publisher<RtkStatus>::SharedPtr pub_status_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RtkNode>());
  rclcpp::shutdown();
  return 0;
}
