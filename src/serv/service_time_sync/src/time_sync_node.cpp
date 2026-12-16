// =============================================================================
// time_sync_node.cpp — 车端时间同步 Agent（协议 2.2.7 / 2.2.8）
// -----------------------------------------------------------------------------
// 职责：
//   1. 上行：启动时立即 + 之后每 interval_hours 小时，向 /cloud/time_sync_req
//      发布一条 TimeSyncRequest（t1 = 车端发送时刻 UTC 毫秒；header.msg_id 作
//      为请求关联键）。service_cloud_comm 会转成 MQTT cmd/time_sync_req。
//   2. 下行：订阅 /time_sync/response（service_cloud_comm 从 MQTT cmd/time_sync_resp
//      解码而来），收到时填 t4 = 当前时刻，按协议公式计算：
//        offset = ((t2 - t1) + (t3 - t4)) / 2
//        delay  = (t4 - t1) - (t3 - t2)
//      日志输出并缓存最近一次 offset（模拟"应用对时"；真实硬件会据此调
//      adjtimex/chrony，本模拟节点不修改系统时钟，只证明链路与算法正确）。
// 协议参考：移动售卖车云端与端侧通信协议 v1.3 §2.2.7/§2.2.8 及附录 D3。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/protocol_header.hpp"
#include "robot_msgs/msg/time_sync_request.hpp"
#include "robot_msgs/msg/time_sync_response.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

using robot_msgs::msg::ProtocolHeader;
using robot_msgs::msg::TimeSyncRequest;
using robot_msgs::msg::TimeSyncResponse;

class TimeSyncNode : public rclcpp::Node {
 public:
  TimeSyncNode() : Node("time_sync") {
    this->declare_parameter<std::string>("cart_id", "cart-0000001");
    this->declare_parameter<double>("interval_hours", 6.0);  // 协议 §D3：周期对时
    cart_id_ = this->get_parameter("cart_id").as_string();

    pub_req_ = this->create_publisher<TimeSyncRequest>("/cloud/time_sync_req", 10);
    sub_resp_ = this->create_subscription<TimeSyncResponse>(
        "/time_sync/response", 10,
        std::bind(&TimeSyncNode::on_response, this, std::placeholders::_1));

    const double hours = std::max(0.01, this->get_parameter("interval_hours").as_double());
    const int64_t period_ms = static_cast<int64_t>(hours * 3600.0 * 1000.0);

    // 启动时立即发一次（on_connect 语义：连上云端后立刻对时），再按周期发
    publish_request();
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(period_ms),
        std::bind(&TimeSyncNode::publish_request, this));

    RCLCPP_INFO(this->get_logger(),
                "time_sync started: cart_id=%s, interval=%.2fh (%ldms)",
                cart_id_.c_str(), hours, period_ms);
  }

 private:
  int64_t now_ms() const {
    return this->now().nanoseconds() / 1000000LL;
  }

  void publish_request() {
    TimeSyncRequest m;
    const uint64_t seq = ++seq_;
    m.header.msg_id = cart_id_ + "-time-req-" + std::to_string(seq);
    m.header.timestamp_ms = now_ms();
    m.header.protocol_version = "1.3";
    m.header.cart_id = cart_id_;
    m.t1 = m.header.timestamp_ms;
    {
      std::lock_guard<std::mutex> lk(last_req_mtx_);
      last_req_msg_id_ = m.header.msg_id;
      last_req_t1_ = m.t1;
    }
    pub_req_->publish(m);
    RCLCPP_INFO(this->get_logger(), "published time_sync_req: msg_id=%s t1=%ld",
                m.header.msg_id.c_str(), m.t1);
  }

  void on_response(const TimeSyncResponse::SharedPtr msg) {
    const int64_t t4 = now_ms();
    // 校验关联键：只处理与最近一次请求匹配的响应（忽略过期/重复）
    {
      std::lock_guard<std::mutex> lk(last_req_mtx_);
      if (msg->header.msg_id != last_req_msg_id_) {
        RCLCPP_WARN(this->get_logger(),
                    "time_sync_resp msg_id=%s mismatch last_req=%s, ignored",
                    msg->header.msg_id.c_str(), last_req_msg_id_.c_str());
        return;
      }
    }
    const int64_t t1 = msg->t1;
    const int64_t t2 = msg->t2;
    const int64_t t3 = msg->t3;
    // offset = ((t2-t1)+(t3-t4))/2 ; delay = (t4-t1)-(t3-t2)
    const int64_t offset = ((t2 - t1) + (t3 - t4)) / 2;
    const int64_t delay = (t4 - t1) - (t3 - t2);
    {
      std::lock_guard<std::mutex> lk(offset_mtx_);
      last_offset_ms_ = offset;
      last_delay_ms_ = delay;
      ++sync_count_;
    }
    RCLCPP_INFO(this->get_logger(),
                "time_sync OK: msg_id=%s t1=%ld t2=%ld t3=%ld t4=%ld | offset=%ldms delay=%ldms | server=%ld tz=%s(%s)",
                msg->header.msg_id.c_str(), t1, t2, t3, t4,
                offset, delay, msg->server_time_utc,
                msg->timezone_id.c_str(), msg->timezone_offset.c_str());
  }

  rclcpp::Publisher<TimeSyncRequest>::SharedPtr pub_req_;
  rclcpp::Subscription<TimeSyncResponse>::SharedPtr sub_resp_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string cart_id_;
  std::atomic<uint64_t> seq_{0};

  std::mutex last_req_mtx_;
  std::string last_req_msg_id_;
  int64_t last_req_t1_{0};

  std::mutex offset_mtx_;
  int64_t last_offset_ms_{0};
  int64_t last_delay_ms_{0};
  uint64_t sync_count_{0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TimeSyncNode>());
  rclcpp::shutdown();
  return 0;
}
