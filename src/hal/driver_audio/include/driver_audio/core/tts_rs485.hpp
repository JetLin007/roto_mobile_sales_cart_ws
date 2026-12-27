#ifndef DRIVER_AUDIO_CORE_TTS_RS485_HPP_
#define DRIVER_AUDIO_CORE_TTS_RS485_HPP_

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace driver_audio {
namespace core {

// =============================================================================
// TtsRs485：BY-E001 TTS 模块 RS485 通信封装（自有协议，模块说明书 V1.2 §6.2）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时（接口裁决 D6）。
//
// 协议要点：
//   - 串口固定 9600 8N1
//   - 播报：发送 ASCII '#' + 文本（GB2312 编码），模块回复 "OK"
//   - 内联标记拼在文本前：[mN] 发音人(3/51/52/53/54/55)、[vN] 音量(1-10)
//   - 模块仅在收帧后回 "OK"（实测 ~0.1s），不会回报"播报完成"；播报期间写入新帧会打断当前播报。
//     因此 speak 内部按上一条文本长度估算播报时长做节流，保证连续下发时每条都能播完整。
//
// 无硬件降级（dry_run=true）：串口打开失败只记 available=false、播报时打日志，
// 不抛异常、不崩溃，方便 PC 联调验证查库与拼装逻辑。
// =============================================================================
class TtsRs485 {
 public:
  using LogFn = std::function<void(const std::string &)>;

  TtsRs485();
  ~TtsRs485();

  // 打开串口。dry_run=true 时打开失败仅置 available=false（不报错）。
  bool open(const std::string & port, uint32_t baud, double timeout_sec, bool dry_run);
  void close();
  bool is_available() const { return fd_ >= 0; }

  // 注入日志回调（node 层把 rclcpp logger 包进来；core 不依赖 rclcpp）
  void set_logger(LogFn fn) { log_ = std::move(fn); }

  // 拼装 BY-E001 自有协议帧：'#' + [mN](合法发音人) + [vN](1-10) + text，整体 UTF-8→GB2312
  static std::vector<uint8_t> build_frame(const std::string & text,
                                          int speaker, int volume);

  // 同步播报一条：发帧 → 等回复 → 返回是否成功。
  // 模块真实应答 "OK" 后，按 estimate_speak_ms(text) 记录预计播报结束时刻（busy_until），
  // 下一条写入前先等到该时刻 + inter_msg_ms，避免打断上一条播报；无应答设备不占位。
  // 无硬件 dry-run 时不做节流（只打日志）。
  bool speak(const std::string & text, int speaker, int volume, int inter_msg_ms);

  // 按字数估算播报时长（ms）：300 + 中文/全角 280/字 + ASCII 150/字（保守值，宁长勿短）
  static int64_t estimate_speak_ms(const std::string & text);

  // BY-E001 合法发音人编号（说明书 §7）
  static bool is_valid_speaker(int speaker);

 private:
  bool open_serial();
  bool write_all(const std::vector<uint8_t> & data);
  void log(const std::string & s) const;

  int fd_ = -1;
  bool dry_run_ = true;
  double timeout_sec_ = 2.0;
  uint32_t baud_ = 9600;
  std::string port_;
  LogFn log_;
  int64_t last_err_log_ms_ = 0;  // 串口错误日志限流（5s）
  int64_t busy_until_ms_ = 0;    // 预计播报结束时刻（单调时钟 ms），节流用
};

}  // namespace core
}  // namespace driver_audio

#endif  // DRIVER_AUDIO_CORE_TTS_RS485_HPP_
