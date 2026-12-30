#ifndef DRIVER_NPU_PERCEPTION_PERCEPTION_CORE_HPP_
#define DRIVER_NPU_PERCEPTION_PERCEPTION_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

// =============================================================================
// PerceptionCore：NPU 感知 HAL 的纯逻辑核心（不依赖 ROS / rclcpp，可 gtest 直测）
// -----------------------------------------------------------------------------
// 职责（方案①：NPU 推理留在 HAL 层）：
//   - 对 rknn 原始输出的检测框做 HAL 侧标准化：
//     置信度门限过滤、bbox 越界裁剪、距离估算（无深度时 NaN 占位）
//   - 不读时钟、不发 ROS 消息；node 壳只做图像订阅与本核心的调用编排
//
// 明确不做：
//   - 不直接调 rknn 推理（推理放 src/node 或单独 hw_impl，本核心只做后处理）
//   - 不做感知融合/跟踪/规划（那是算法容器的职责）
// =============================================================================
namespace driver_npu_perception {
namespace core {

struct Detection {
  uint8_t class_id{0};
  float confidence{0.0f};
  int x1{0}, y1{0}, x2{0}, y2{0};   // 像素 bbox
  float distance_m{NAN};            // 估算距离（无深度=NaN）
};

class PerceptionCore {
 public:
  struct Config {
    float confidence_threshold{0.5f};  // 置信度门限，低于此值丢弃
    int min_bbox_area{32};             // bbox 面积下限（像素^2），滤掉噪点
    int image_width{640};              // 用于 bbox 越界裁剪
    int image_height{480};
  };

  void set_config(const Config& cfg) { cfg_ = cfg; }
  const Config& config() const { return cfg_; }

  // 后处理入口：对一帧原始检测做过滤+裁剪，返回标准化后的列表。
  // 入参 detections 为推理原始输出；本函数不修改入参，返回新列表。
  std::vector<Detection> process(const std::vector<Detection>& raw) const {
    std::vector<Detection> out;
    out.reserve(raw.size());
    for (const auto& d : raw) {
      // 1. 置信度门限
      if (d.confidence < cfg_.confidence_threshold) continue;
      // 2. bbox 越界裁剪
      Detection c = d;
      c.x1 = clamp_i(c.x1, 0, cfg_.image_width - 1);
      c.x2 = clamp_i(c.x2, 0, cfg_.image_width - 1);
      c.y1 = clamp_i(c.y1, 0, cfg_.image_height - 1);
      c.y2 = clamp_i(c.y2, 0, cfg_.image_height - 1);
      // 3. 面积过滤
      int w = c.x2 - c.x1;
      int h = c.y2 - c.y1;
      if (w * h < cfg_.min_bbox_area) continue;
      out.push_back(c);
    }
    // 4. 按置信度降序（算法侧取 top-N 更方便）
    std::sort(out.begin(), out.end(),
              [](const Detection& a, const Detection& b) {
                return a.confidence > b.confidence;
              });
    return out;
  }

 private:
  static int clamp_i(int v, int lo, int hi) {
    return std::min(std::max(v, lo), hi);
  }
  Config cfg_;
};

}  // namespace core
}  // namespace driver_npu_perception

#endif  // DRIVER_NPU_PERCEPTION_PERCEPTION_CORE_HPP_
