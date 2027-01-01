// 鱼眼相机 UVC 采集节点（左右各一，由 namespace 区分）。
//
// 用途：两侧避障 + 手势识别（招手停车）。算法团队（roto-algo 容器）订阅
//   ~/image_raw (bgr8) 和 ~/image_raw/compressed (jpeg)。
//
// 硬件：UVC 免驱（VID=05a3 PID=9230，LRCP_V1080P），OpenCV VideoCapture(V4L2) 抓帧。
// 不做 RK MPP 硬编 H265——鱼眼图不上云，算法侧直接消费 raw/compressed 即可。
//
// 启动示例（左右各一，launch 中用 namespace 区分）：
//   ros2 run driver_camera driver_camera_hw --ros-args -r __ns:=/camera_fisheye_left \
//       -p camera_device:=/dev/video41 -p width:=1280 -p height:=720 -p fps:=30 \
//       -p frame_id:=camera_fisheye_left_link
//
// 输出 topic（相对 namespace）：
//   ~/image_raw            sensor_msgs/Image (bgr8)
//   ~/image_raw/compressed sensor_msgs/CompressedImage (jpeg, quality 80)
//   ~/camera_info          sensor_msgs/CameraInfo (占位，内参待标定后填)

#include <opencv2/opencv.hpp>

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace driver_camera {

class UvcCameraNode : public rclcpp::Node {
public:
  explicit UvcCameraNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("driver_camera_hw", options) {
    // ---- 参数 ----
    device_ = this->declare_parameter("camera_device", "/dev/video0");
    width_ = this->declare_parameter("width", 1280);
    height_ = this->declare_parameter("height", 720);
    fps_ = this->declare_parameter("fps", 30);
    jpeg_quality_ = this->declare_parameter("jpeg_quality", 80);
    frame_id_ = this->declare_parameter("frame_id", "camera_fisheye_link");

    // ---- 发布者（相对 namespace，左右靠 __ns 区分；相对名解析为 <ns>/image_raw）----
    pub_raw_ = this->create_publisher<sensor_msgs::msg::Image>("image_raw", 10);
    pub_compressed_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "image_raw/compressed", 10);
    pub_info_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", 10);

    // ---- 打开 UVC 设备 ----
    if (!OpenDevice()) {
      RCLCPP_ERROR(this->get_logger(),
          "UVC 打开失败: %s（将每 2s 重试）", device_.c_str());
      retry_timer_ = this->create_wall_timer(
          std::chrono::seconds(2),
          std::bind(&UvcCameraNode::RetryOpen, this));
      return;
    }

    StartCaptureTimer();
  }

  ~UvcCameraNode() override {
    if (cap_.isOpened()) {
      cap_.release();
    }
  }

protected:
  bool OpenDevice() {
    cap_.release();
    // CAP_V4L2 显式走 V4L2 后端，避免 OpenCV 默认 gstreamer 路径
    cap_.open(device_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      return false;
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);

    int actual_w = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    int actual_h = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    double actual_fps = cap_.get(cv::CAP_PROP_FPS);

    RCLCPP_INFO(this->get_logger(),
        "UVC 打开成功: %s @ %dx%d @ %.1ffps (请求 %dx%d @ %dfps), frame_id=%s",
        device_.c_str(), actual_w, actual_h, actual_fps,
        width_, height_, fps_, frame_id_.c_str());

    // 预填 CameraInfo 占位（内参待标定后填到 yaml，这里只给尺寸）
    info_msg_.height = actual_h;
    info_msg_.width = actual_w;
    info_msg_.distortion_model = "plumb_bob";  // 鱼眼待标定，先占位
    info_msg_.d = std::vector<double>(5, 0.0);
    info_msg_.k = {1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0};  // 占位单位阵
    info_msg_.r = {1.0,0.0,0.0,  0.0,1.0,0.0,  0.0,0.0,1.0};
    info_msg_.p = {1.0,0.0,0.0,0.0,  0.0,1.0,0.0,0.0,  0.0,0.0,1.0,0.0};
    return true;
  }

  void StartCaptureTimer() {
    // 按请求 fps 定周期；实际帧率以 cap.read 阻塞返回为准
    auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / fps_));
    capture_timer_ = this->create_wall_timer(
        period, std::bind(&UvcCameraNode::CaptureLoop, this));
  }

  void RetryOpen() {
    if (OpenDevice()) {
      RCLCPP_INFO(this->get_logger(), "UVC 重连成功: %s", device_.c_str());
      retry_timer_.reset();
      StartCaptureTimer();
    }
  }

  void CaptureLoop() {
    cv::Mat frame;
    if (!cap_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "UVC 读帧失败: %s（释放后等待重连）", device_.c_str());
      capture_timer_.reset();
      cap_.release();
      retry_timer_ = this->create_wall_timer(
          std::chrono::seconds(2),
          std::bind(&UvcCameraNode::RetryOpen, this));
      return;
    }

    rclcpp::Time stamp = this->now();
    std::string frame_id = frame_id_;

    // ---- raw image (bgr8) ----
    auto raw = std::make_unique<sensor_msgs::msg::Image>();
    raw->header.stamp = stamp;
    raw->header.frame_id = frame_id;
    raw->height = frame.rows;
    raw->width = frame.cols;
    raw->encoding = "bgr8";
    raw->is_bigendian = 0;
    raw->step = static_cast<uint32_t>(frame.cols * frame.elemSize());
    size_t size = frame.total() * frame.elemSize();
    raw->data.resize(size);
    memcpy(raw->data.data(), frame.data, size);
    pub_raw_->publish(std::move(raw));

    // ---- compressed jpeg ----
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
    std::vector<uchar> buf;
    if (cv::imencode(".jpg", frame, buf, params)) {
      auto comp = std::make_unique<sensor_msgs::msg::CompressedImage>();
      comp->header.stamp = stamp;
      comp->header.frame_id = frame_id;
      comp->format = "jpeg";
      comp->data.assign(buf.begin(), buf.end());
      pub_compressed_->publish(std::move(comp));
    }

    // ---- camera_info（与图像同时间戳）----
    info_msg_.header.stamp = stamp;
    info_msg_.header.frame_id = frame_id;
    pub_info_->publish(info_msg_);
  }

private:
  // 参数
  std::string device_;
  int width_;
  int height_;
  int fps_;
  int jpeg_quality_;
  std::string frame_id_;

  // 设备
  cv::VideoCapture cap_;

  // 发布者
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_raw_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_compressed_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_info_;

  // 定时器
  rclcpp::TimerBase::SharedPtr capture_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;

  // CameraInfo 占位（内参待标定）
  sensor_msgs::msg::CameraInfo info_msg_;
};

}  // namespace driver_camera

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_camera::UvcCameraNode>());
  rclcpp::shutdown();
  return 0;
}
