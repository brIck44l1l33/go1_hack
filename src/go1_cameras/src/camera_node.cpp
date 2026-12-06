#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#ifdef WITH_UNITREE_SDK
#include <UnitreeCameraSDK.hpp>
#endif

using Image = sensor_msgs::msg::CompressedImage;
using Publisher = rclcpp::Publisher<Image>;

class CameraNode : public rclcpp::Node {
public:
  CameraNode() : Node("go1_cameras") {
    source_ = declare_parameter<std::string>("source", "sdk");
    name_ = declare_parameter<std::string>("camera_name", "left");
    eye_ = declare_parameter<std::string>("eye", "left");
    device_ = declare_parameter<int>("device_node", 0);
    width_ = declare_parameter<int>("capture_width", 1856);
    height_ = declare_parameter<int>("capture_height", 800);
    capture_fps_ = declare_parameter<int>("capture_fps", 30);
    fps_ = declare_parameter<double>("publish_fps", 10.0);
    quality_ = declare_parameter<int>("jpeg_quality", 85);
    output_width_ = declare_parameter<int>("output_width", 0);
    output_height_ = declare_parameter<int>("output_height", 0);
    timestamp_mode_ = declare_parameter<std::string>("timestamp_mode", "sdk");
    reliable_ = declare_parameter<bool>("reliable", false);
    verify_position_ = declare_parameter<bool>("verify_position", true);
    test_file_ = declare_parameter<std::string>("test_file", "");
    if (name_ != "left" && name_ != "right") throw std::invalid_argument("camera_name must be left or right");
    if (source_ != "sdk" && source_ != "synthetic" && source_ != "file") throw std::invalid_argument("source must be sdk, synthetic or file");
    if (eye_ != "left" && eye_ != "right" && eye_ != "both") throw std::invalid_argument("eye must be left, right or both");
    if (timestamp_mode_ != "sdk" && timestamp_mode_ != "receipt") throw std::invalid_argument("timestamp_mode must be sdk or receipt");
    if (device_ < 0 || !std::isfinite(fps_) || fps_ < 0.1 || fps_ > capture_fps_ || quality_ < 1 || quality_ > 100 ||
        output_width_ < 0 || output_height_ < 0 || ((output_width_ == 0) != (output_height_ == 0))) throw std::invalid_argument("Invalid FPS, device, JPEG or output dimensions");
    if (!((width_ == 1856 && height_ == 800 && capture_fps_ == 30) || (width_ == 928 && height_ == 400 && (capture_fps_ == 30 || capture_fps_ == 60)))) throw std::invalid_argument("Unsupported SDK capture mode");
    // Parameters are startup configuration, not dynamically reconfigured.
    auto qos = rclcpp::SensorDataQoS().keep_last(3);
    if (reliable_) qos.reliable();
    auto base = "/camera/" + name_;
    primary_ = create_publisher<Image>(base + "/image_raw/compressed", qos);
    if (eye_ == "both") {
      secondary_ = create_publisher<Image>(base + "/right_eye/image_raw/compressed", qos);
    }
    if (source_ == "sdk") {
#ifdef WITH_UNITREE_SDK
      camera_ = std::make_unique<UnitreeCamera>(device_);
      if (!camera_->isOpened()) throw std::runtime_error("SDK cannot open video device");
      const int pos = camera_->getPosNumber();
      RCLCPP_INFO(get_logger(), "SDK camera position=%d, device=%d", pos, device_);
      if (verify_position_ && pos != (name_ == "left" ? 3 : 4)) throw std::runtime_error("Camera position mismatch: check physical module and video device");
      if (!camera_->setRawFrameSize(cv::Size(width_, height_)) || !camera_->setRawFrameRate(capture_fps_)) throw std::runtime_error("SDK refused capture settings");
      if (!camera_->startCapture(false, false)) throw std::runtime_error("SDK failed to start capture");
      capturing_ = true;
#else
      throw std::runtime_error("SDK support disabled at build time; rebuild WITH_UNITREE_SDK=ON");
#endif
    } else if (source_ == "file") {
      if (test_file_.empty()) throw std::invalid_argument("Set test_file for file mode");
      file_ = cv::imread(test_file_, cv::IMREAD_COLOR);
      if (file_.empty()) throw std::runtime_error("Cannot read test image");
    }
    if (source_ != "sdk") RCLCPP_WARN(get_logger(), "TEST SOURCE %s: NOT physical camera evidence", source_.c_str());
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / fps_));
    timer_ = create_wall_timer(period, [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "Publishing %s at %.1f Hz (eye=%s, JPEG=%d)", base.c_str(), fps_, eye_.c_str(), quality_);
  }
  ~CameraNode() override {
    if (timer_) timer_->cancel();
#ifdef WITH_UNITREE_SDK
    if (capturing_ && camera_) {
      try { camera_->stopCapture(); } catch (...) {}
    }
#endif
  }
private:
  builtin_interfaces::msg::Time stamp_for(int64_t us) {
    const auto receipt = now();
    // SDK documents epoch microseconds. Reject zero, implausible and stale clock values.
    if (source_ == "sdk" && timestamp_mode_ == "sdk" && !get_parameter("use_sim_time").as_bool()) {
      const int64_t receipt_us = receipt.nanoseconds() / 1000;
      if (us > 0 && us / 1000000 <= 2147483647LL && std::abs(static_cast<long double>(us) - receipt_us) <= 5000000.0L) {
        builtin_interfaces::msg::Time stamp;
        stamp.sec = static_cast<int32_t>(us / 1000000);
        stamp.nanosec = static_cast<uint32_t>((us % 1000000) * 1000);
        return stamp;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "SDK timestamp invalid/out of sync; using receipt time");
    }
    return static_cast<builtin_interfaces::msg::Time>(receipt);
  }
  void publish_eye(const cv::Mat& img, const std::string& eye, const builtin_interfaces::msg::Time& stamp, const Publisher::SharedPtr& pub) {
    cv::Mat frame = img;
    if (output_width_ > 0) cv::resize(img, frame, cv::Size(output_width_, output_height_), 0, 0, cv::INTER_AREA);
    if (frame.type() != CV_8UC3 && frame.type() != CV_8UC1) throw std::runtime_error("Unexpected SDK pixel format; expected 8-bit BGR/mono");
    Image msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = name_ + "_" + eye + "_optical_frame";
    msg.format = frame.channels() == 3 ? "bgr8; jpeg compressed bgr8" : "mono8; jpeg compressed mono8";
    if (!cv::imencode(".jpg", frame, msg.data, {cv::IMWRITE_JPEG_QUALITY, quality_})) throw std::runtime_error("JPEG encoding failed");
    pub->publish(msg);
  }
  void tick() {
    try {
      cv::Mat raw;
      int64_t us = 0;
      if (source_ == "sdk") {
#ifdef WITH_UNITREE_SDK
        std::chrono::microseconds t{0};
        if (!camera_->isOpened() || !camera_->getRawFrame(raw, t) || raw.empty()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No camera frame; check SDK/device");
          return;
        }
        us = t.count();
        if (us > 0 && us == last_us_) return; // avoid republishing same capture
        last_us_ = us;
#else
        return;
#endif
      } else {
        // File mode treats input as a single-eye image and duplicates it.
        cv::Mat a(height_, width_/2, CV_8UC3, cv::Scalar(40, 40, 40));
        cv::Mat b = a.clone();
        if (source_ == "file") {
          cv::resize(file_, a, a.size()); b = a.clone();
        } else {
          ++counter_;
          cv::putText(a, "TEST " + name_ + " RIGHT " + std::to_string(counter_), {10, 40}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
          cv::putText(b, "TEST " + name_ + " LEFT " + std::to_string(counter_), {10, 40}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 0}, 2);
        }
        cv::hconcat(a, b, raw);
      }
      if (raw.cols != width_ || raw.rows != height_) throw std::runtime_error("Unexpected stereo frame dimensions; check SDK capture mode");
      // Official raw example: first half is RIGHT eye, second is LEFT eye.
      const cv::Mat right = raw(cv::Rect(0, 0, raw.cols/2, raw.rows));
      const cv::Mat left = raw(cv::Rect(raw.cols/2, 0, raw.cols/2, raw.rows));
      auto stamp = stamp_for(us);
      if (eye_ == "right") publish_eye(right, "right", stamp, primary_);
      else publish_eye(left, "left", stamp, primary_);
      if (secondary_) publish_eye(right, "right", stamp, secondary_);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Capture/publish failed: %s", e.what());
    }
  }
  std::string source_, name_, eye_, timestamp_mode_, test_file_;
  int device_, width_, height_, capture_fps_, quality_, output_width_, output_height_;
  double fps_;
  bool reliable_, verify_position_;
  int64_t last_us_ = 0;
  uint64_t counter_ = 0;
  cv::Mat file_;
  Publisher::SharedPtr primary_, secondary_;
  rclcpp::TimerBase::SharedPtr timer_;
#ifdef WITH_UNITREE_SDK
  std::unique_ptr<UnitreeCamera> camera_;
  bool capturing_ = false;
#endif
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try { auto node = std::make_shared<CameraNode>(); rclcpp::spin(node); }
  catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("go1_cameras"), "%s", e.what()); status = 1; }
  if (rclcpp::ok()) rclcpp::shutdown();
  return status;
}
