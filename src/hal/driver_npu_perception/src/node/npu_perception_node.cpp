// =============================================================================
// npu_perception_node.cpp — NPU 感知 HAL 的 ROS 壳（L2-HAL，方案①）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做 ROS 收发，检测后处理全在 perception_core.hpp。
//
// 职责（骨架版）：
//   - 订阅相机图像（/sensor/camera/*，topic 可参数化）
//   - 每帧图像触发"推理"（当前骨架：返回空检测列表；rknn 推理后续接入）
//   - 经 PerceptionCore 后处理（置信度门限/裁剪/面积过滤）→ 发 /perception/detections
//   - 算法容器订阅此 topic 做融合/规划
//
// 后续接入 rknn 的位置（算法团队无需改动 topic 契约）：
//   - 在 image_callback 里调 rknn 推理，把原始检测框填入 raw_detections，
//     其余后处理与发布逻辑本骨架已就绪。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_npu_perception/perception_core.hpp"

#include "robot_msgs/msg/perception_frame.hpp"
#include "robot_msgs/msg/perception_detection.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <memory>
#include <string>

using robot_msgs::msg::PerceptionDetection;
using robot_msgs::msg::PerceptionFrame;
using sensor_msgs::msg::Image;
namespace core = driver_npu_perception::core;

class NpuPerceptionNode : public rclcpp::Node {
 public:
  NpuPerceptionNode() : Node("driver_npu_perception") {
    // ---- 参数 ----
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("camera_input_topic", "/sensor/camera/front/image_raw");
    this->declare_parameter("output_topic", "/perception/detections");
    this->declare_parameter("camera_frame", "front_cam");
    this->declare_parameter("model_version", "skeleton-0.0.1");
    this->declare_parameter("confidence_threshold", 0.5);
    this->declare_parameter("min_bbox_area", 32);
    this->declare_parameter("image_width", 640);
    this->declare_parameter("image_height", 480);

    cart_id_ = this->get_parameter("cart_id").as_string();
    camera_frame_ = this->get_parameter("camera_frame").as_string();
    model_version_ = this->get_parameter("model_version").as_string();

    core::PerceptionCore::Config cfg;
    cfg.confidence_threshold = static_cast<float>(this->get_parameter("confidence_threshold").as_double());
    cfg.min_bbox_area = this->get_parameter("min_bbox_area").as_int();
    cfg.image_width = this->get_parameter("image_width").as_int();
    cfg.image_height = this->get_parameter("image_height").as_int();
    core_.set_config(cfg);

    // ---- 发布 ----
    pub_detections_ = this->create_publisher<PerceptionFrame>(
        this->get_parameter("output_topic").as_string(), 10);

    // ---- 订阅：相机图像 ----
    sub_camera_ = this->create_subscription<Image>(
        this->get_parameter("camera_input_topic").as_string(), 10,
        std::bind(&NpuPerceptionNode::image_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
                "driver_npu_perception started (skeleton): frame=%s model=%s in=%s out=%s",
                camera_frame_.c_str(), model_version_.c_str(),
                this->get_parameter("camera_input_topic").as_string().c_str(),
                this->get_parameter("output_topic").as_string().c_str());
  }

 private:
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }

  void image_callback(const Image::SharedPtr /*msg*/) {
    // ---- 推理入口（骨架版：返回空检测列表）----
    // TODO(hal): 后续在此调 rknn 推理，把结果填入 raw_detections：
    //   std::vector<core::Detection> raw;
    //   rknn_run(...);  // 模型推理
    //   for (每个输出框) raw.push_back({class_id, conf, x1,y1,x2,y2, dist});
    std::vector<core::Detection> raw;  // 骨架：无推理，空列表

    // ---- HAL 后处理（纯逻辑）----
    auto filtered = core_.process(raw);

    // ---- 封帧发布 ----
    PerceptionFrame frame;
    frame.header.msg_id = cart_id_ + "-perc-" + std::to_string(++seq_);
    frame.header.timestamp_ms = now_ms();
    frame.header.protocol_version = "1.3";
    frame.header.cart_id = cart_id_;
    frame.camera_frame = camera_frame_;
    frame.model_version = model_version_;
    frame.infer_ms = 0.0f;  // TODO: 实测推理耗时
    for (const auto& d : filtered) {
      PerceptionDetection out;
      out.class_id = d.class_id;
      out.confidence = d.confidence;
      out.x1 = d.x1;
      out.y1 = d.y1;
      out.x2 = d.x2;
      out.y2 = d.y2;
      out.distance_m = d.distance_m;
      frame.detections.push_back(out);
    }
    pub_detections_->publish(frame);
  }

  // ---- 状态 ----
  std::string cart_id_;
  std::string camera_frame_;
  std::string model_version_;
  core::PerceptionCore core_;
  std::atomic<uint64_t> seq_{0};

  // ---- ROS 句柄 ----
  rclcpp::Publisher<PerceptionFrame>::SharedPtr pub_detections_;
  rclcpp::Subscription<Image>::SharedPtr sub_camera_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NpuPerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
