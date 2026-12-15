// =============================================================================
// chassis_hw_impl.cpp — 底盘驱动真实硬件实现（termios + Modbus RTU 主站）
// -----------------------------------------------------------------------------
// 对接 RK3588 上的 STM32 底盘控制板（udev 别名 /dev/cart_485_portN）。
// 线序与 Python 参考 modbus_ctrl.py 完全一致（Step 0 已实测验证）：
//   - 写速度：FC10 原子写 2 寄存器 0x0000(线速度×100) / 0x0001(角速度×100)
//   - 急停  ：FC06 写单寄存器 0x0002 = 2 (CMD_ESTOP)
//   - 读反馈：FC03 读 0x0003~0x0006（实际线/角速度 + 左右电机 CiA402 状态字）
//   - 从站 0x01，波特率 115200，8N1
//
// 串口配置照搬 scripts/modbus_scan.py 中已在 RK3588 验证通过的 _StdSerial：
//   raw 模式（c_iflag/c_oflag/c_lflag = 0），c_cflag = CLOCAL|CREAD|CS8，
//   VMIN=0 VTIME=0（非阻塞读，靠 poll 等超时），O_NONBLOCK 打开。
//
// 注意（CMD_APPLY 已排除）：modbus_ctrl.py 实测写速度序列仅「FC10 写 2 寄存器」
// 即应用目标速度，无需单独写 CMD_APPLY(0x0002=1)。实车电机不转的根因不是缺
// CMD_APPLY，而是 transaction 不抗 STM32 调试垃圾（详见 find_frame 注释）+
// 控制器反馈失败立即锁存 FAULT 不恢复（详见 chassis_controller.cpp）。
// =============================================================================

#include "driver_chassis_rs485/chassis_driver_base.hpp"

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <algorithm>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "driver_chassis_rs485/core/chassis_registers.hpp"
#include "driver_chassis_rs485/core/modbus_rtu.hpp"

namespace driver_chassis_rs485 {

namespace {

// 单调时钟毫秒（事务超时用，不依赖 ROS 时间）
int64_t now_ms_mono() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1'000'000;
}

speed_t baud_to_speed(uint32_t baud) {
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
    default:     return B0;  // 非法值
  }
}

// 在接收缓冲区中定位第一个合法 Modbus 帧：跳过前导垃圾字节，
// 按声明长度 + CRC16 校验，返回帧偏移（找不到返回 -1，*frame_len 输出帧长）。
//
// 为什么需要扫描：底盘 STM32 在收到写指令后会在同一条 UART 上喷非 Modbus 的调试
// 字节（实测抓到 0xA5 同步字、FreeRTOS 任务名 "defaultTask" 等），混在响应前面
// 导致缓冲区帧首错位。原实现假设 buf[0] 就是帧头 → SLAVE_MISMATCH(err=2)/BAD_CRC，
// 连续失败 500ms 即锁存 FAULT 永不恢复，电机不转。扫描定位可跳过这些垃圾。
int find_frame(const std::vector<uint8_t> &buf, uint8_t sl, uint8_t fc, int *frame_len) {
  for (std::size_t i = 0; i + 2 < buf.size(); ++i) {
    if (buf[i] != sl) continue;
    const uint8_t f = buf[i + 1];
    if ((f & 0x7F) != fc) continue;
    int total;
    if (f & 0x80) {
      total = 5;  // 异常响应：slave + (fc|0x80) + exc + crc
    } else if (fc == FC_READ_HOLDING || fc == FC_READ_INPUT) {
      const uint8_t bc = buf[i + 2];
      if (bc == 0 || (bc % 2) != 0) continue;
      total = 3 + bc + 2;
    } else {
      total = 8;  // FC06 / FC10 响应固定 8 字节
    }
    if (static_cast<int>(buf.size()) < i + total) continue;  // 尚未收齐
    const uint16_t calc = crc16_modbus(buf.data() + i, total - 2);
    const uint16_t recv = static_cast<uint16_t>(buf[i + total - 2]) |
                          (static_cast<uint16_t>(buf[i + total - 1]) << 8);
    if (calc == recv) {
      *frame_len = total;
      return static_cast<int>(i);
    }
  }
  return -1;
}

}  // namespace

class ChassisDriverHw : public ChassisDriverBase {
 public:
  ChassisDriverHw() : ChassisDriverBase("chassis_driver_hw") {
    serial_port_ = this->get_parameter("serial_port").as_string();
    baudrate_ = static_cast<uint32_t>(this->get_parameter("baudrate").as_int());
    slave_ = static_cast<uint8_t>(this->get_parameter("slave_id").as_int());
    this->declare_parameter("response_timeout_ms", 50);  // 单帧应答超时（STM32 偶发慢应答，25ms 会丢帧）
    timeout_ms_ = this->get_parameter("response_timeout_ms").as_int();
    RCLCPP_INFO(this->get_logger(),
                "chassis_driver_hw: port=%s baud=%u slave=0x%02X timeout=%dms",
                serial_port_.c_str(), baudrate_, slave_, timeout_ms_);
  }

  ~ChassisDriverHw() override { close_serial(); }

 protected:
  bool hw_open() override {
    if (fd_ >= 0) return true;
    return open_serial();
  }

  bool hw_write_velocity(int16_t linear_reg, int16_t angular_reg) override {
    if (fd_ < 0) return false;
    std::vector<uint16_t> vals = {i16_to_u16(linear_reg), i16_to_u16(angular_reg)};
    ModbusResponse resp;
    // FC10 原子写 0x0000/0x0001 → 应用目标速度（与 modbus_ctrl.py 一致）
    const bool ok = transaction(build_write_multiple(slave_, reg::TARGET_LINEAR, vals),
                                FC_WRITE_MULTIPLE, resp);
    // [CMD_APPLY 备选] 若实车写速度无效，取消下一行注释：追加 FC06 写 0x0002=CMD_APPLY
    // if (ok) { ModbusResponse r2; transaction(build_write_single(slave_, reg::CONTROL_CMD, CMD_APPLY), FC_WRITE_SINGLE, r2); }
    return ok;
  }

  bool hw_write_estop() override {
    if (fd_ < 0) return false;
    ModbusResponse resp;
    // FC06 写 0x0002 = 2（急停）
    return transaction(build_write_single(slave_, reg::CONTROL_CMD, CMD_ESTOP),
                       FC_WRITE_SINGLE, resp);
  }

  bool hw_read_feedback(ChassisFeedback &fb) override {
    if (fd_ < 0) { fb.comm_ok = false; return false; }
    ModbusResponse resp;
    // FC03 读 0x0003 起 4 个寄存器：实际线速/角速 + 左右电机状态字
    if (!transaction(build_read_holding(slave_, reg::ACTUAL_LINEAR, 4),
                     FC_READ_HOLDING, resp) ||
        resp.registers.size() < 4) {
      fb.comm_ok = false;
      return false;
    }
    fb.actual_linear = u16_to_i16(resp.registers[0]);   // ×100，有符号
    fb.actual_angular = u16_to_i16(resp.registers[1]);
    fb.left_status = resp.registers[2];
    fb.right_status = resp.registers[3];
    fb.comm_ok = true;
    // 无独立硬件急停寄存器：estop 由 controller 看门狗/模式机决定，这里置 false
    fb.estop = false;
    fb.fault_code = 0;
    return true;
  }

 private:
  // ---- 串口 ----
  bool open_serial() {
    close_serial();
    const speed_t speed = baud_to_speed(baudrate_);
    if (speed == B0) {
      RCLCPP_ERROR(this->get_logger(), "unsupported baudrate: %u", baudrate_);
      return false;
    }
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      // 限流：串口持续打不开时每 20ms 一次 tick 会刷爆日志，相同错误 5s 内只打一次
      const int64_t now = now_ms_mono();
      if (now - last_err_log_ms_ >= 5000) {
        RCLCPP_ERROR(this->get_logger(), "open %s failed: %s (repeated logs suppressed)",
                     serial_port_.c_str(), std::strerror(errno));
        last_err_log_ms_ = now;
      }
      return false;
    }
    struct termios tio;
    if (tcgetattr(fd_, &tio) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcgetattr failed: %s", std::strerror(errno));
      close_serial();
      return false;
    }
    // raw 8N1，与 _StdSerial 完全一致
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_cflag = CLOCAL | CREAD | CS8;
    tio.c_lflag = 0;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcsetattr failed: %s", std::strerror(errno));
      close_serial();
      return false;
    }
    tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(this->get_logger(), "serial opened: %s @ %u",
                serial_port_.c_str(), baudrate_);
    return true;
  }

  void close_serial() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  // 写满整个请求帧（处理非阻塞 EAGAIN）
  bool write_all(const std::vector<uint8_t> &data) {
    std::size_t off = 0;
    while (off < data.size()) {
      const ssize_t n = ::write(fd_, data.data() + off, data.size() - off);
      if (n > 0) {
        off += static_cast<std::size_t>(n);
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfd{fd_, POLLOUT, 0};
        if (poll(&pfd, 1, 100) <= 0) return false;
      } else {
        return false;
      }
    }
    return true;
  }

  // 发一帧并收响应，返回是否成功（resp 已用 modbus_rtu 解析）。
  // 鲁棒性：用 find_frame 扫描定位合法帧（跳过 STM32 调试垃圾），消费一帧后冲刷
  // 尾部残留；失败日志限流，避免 50Hz 失败刷爆日志。
  bool transaction(const std::vector<uint8_t> &req, uint8_t expected_fc,
                   ModbusResponse &resp) {
    tcflush(fd_, TCIOFLUSH);
    if (!write_all(req)) return false;
    tcdrain(fd_);  // 确保请求帧完全发出后再读（= Python 的 flush）

    std::vector<uint8_t> buf;
    buf.reserve(64);
    const int64_t deadline = now_ms_mono() + timeout_ms_;
    int off = -1;
    int flen = 0;
    while (true) {
      const int remain = static_cast<int>(deadline - now_ms_mono());
      if (remain <= 0) break;
      struct pollfd pfd{fd_, POLLIN, 0};
      // 2ms 粒度轮询：收齐一帧或超时即停，兼顾响应延迟与 CPU
      if (poll(&pfd, 1, std::min(remain, 2)) > 0) {
        uint8_t tmp[128];
        const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
        if (n > 0) buf.insert(buf.end(), tmp, tmp + n);
      }
      off = find_frame(buf, slave_, expected_fc, &flen);
      if (off >= 0) break;
    }

    if (off < 0) {
      const int64_t now = now_ms_mono();
      if (now - last_err_log_ms_ >= 1000) {
        RCLCPP_WARN(this->get_logger(),
                    "modbus fc=0x%02X no valid frame (buf=%zu) within %dms "
                    "(STM32 debug bytes or slow reply; retry next tick)",
                    expected_fc, buf.size(), timeout_ms_);
        last_err_log_ms_ = now;
      }
      return false;
    }

    switch (expected_fc) {
      case FC_READ_HOLDING:
      case FC_READ_INPUT:
        resp = parse_read_response(buf.data() + off, flen, slave_, expected_fc);
        break;
      case FC_WRITE_SINGLE:
        resp = parse_write_single_response(buf.data() + off, flen, slave_);
        break;
      case FC_WRITE_MULTIPLE:
        resp = parse_write_multiple_response(buf.data() + off, flen, slave_);
        break;
      default:
        return false;
    }
    if (resp.error != ModbusError::OK) {
      const int64_t now = now_ms_mono();
      if (now - last_err_log_ms_ >= 1000) {
        RCLCPP_WARN(this->get_logger(), "modbus fc=0x%02X parse fail: err=%d",
                    expected_fc, static_cast<int>(resp.error));
        last_err_log_ms_ = now;
      }
      return false;
    }
    // 消费一帧后冲刷尾部残留/调试垃圾，避免污染下一事务
    tcflush(fd_, TCIFLUSH);
    return true;
  }

  // 参数
  std::string serial_port_;
  uint32_t baudrate_ = DEFAULT_BAUDRATE;
  uint8_t slave_ = DEFAULT_SLAVE;
  int timeout_ms_ = 50;

  int fd_ = -1;  // 串口文件描述符
  int64_t last_err_log_ms_ = 0;  // 串口错误日志限流时间戳
};

}  // namespace driver_chassis_rs485

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<driver_chassis_rs485::ChassisDriverHw>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
