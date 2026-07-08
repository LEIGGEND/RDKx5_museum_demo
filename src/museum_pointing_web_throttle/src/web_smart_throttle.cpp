#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include "ai_msgs/msg/perception_targets.hpp"
#include "rclcpp/rclcpp.hpp"

class WebSmartThrottle : public rclcpp::Node {
 public:
  WebSmartThrottle() : rclcpp::Node("web_smart_throttle") {
    input_topic_ = declare_parameter<std::string>(
        "input_topic", "/hobot_mono2d_body_detection");
    output_topic_ = declare_parameter<std::string>(
        "output_topic", "/museum_pointing/web_smart");
    max_output_fps_ = std::max(0.0, declare_parameter<double>("max_output_fps", 8.0));
    if (max_output_fps_ > 0.0) {
      min_publish_interval_ = rclcpp::Duration::from_seconds(1.0 / max_output_fps_);
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    publisher_ = create_publisher<ai_msgs::msg::PerceptionTargets>(output_topic_, qos);
    subscription_ = create_subscription<ai_msgs::msg::PerceptionTargets>(
        input_topic_, qos,
        std::bind(&WebSmartThrottle::handle_message, this, std::placeholders::_1));

    if (max_output_fps_ > 0.0) {
      const auto flush_period = std::chrono::duration<double>(
          std::max(0.01, 0.5 / max_output_fps_));
      flush_timer_ = create_wall_timer(
          std::chrono::duration_cast<std::chrono::nanoseconds>(flush_period),
          std::bind(&WebSmartThrottle::flush_pending, this));
    }

    RCLCPP_INFO(
        get_logger(),
        "web_smart_throttle started (input_topic=%s, output_topic=%s, max_output_fps=%.2f)",
        input_topic_.c_str(), output_topic_.c_str(), max_output_fps_);
  }

 private:
  void handle_message(const ai_msgs::msg::PerceptionTargets::ConstSharedPtr msg) {
    const auto now_time = now();
    if (should_publish(now_time)) {
      publisher_->publish(*msg);
      last_publish_time_ = now_time;
      has_last_publish_time_ = true;
      pending_message_.reset();
      return;
    }
    pending_message_ = msg;
  }

  void flush_pending() {
    if (!pending_message_) {
      return;
    }
    const auto now_time = now();
    if (!should_publish(now_time)) {
      return;
    }
    publisher_->publish(*pending_message_);
    pending_message_.reset();
    last_publish_time_ = now_time;
    has_last_publish_time_ = true;
  }

  bool should_publish(const rclcpp::Time & now_time) const {
    if (max_output_fps_ <= 0.0 || !has_last_publish_time_) {
      return true;
    }
    return (now_time - last_publish_time_) >= min_publish_interval_;
  }

  std::string input_topic_;
  std::string output_topic_;
  double max_output_fps_{0.0};
  bool has_last_publish_time_{false};
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Duration min_publish_interval_{0, 0};
  ai_msgs::msg::PerceptionTargets::ConstSharedPtr pending_message_;
  rclcpp::Publisher<ai_msgs::msg::PerceptionTargets>::SharedPtr publisher_;
  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WebSmartThrottle>());
  rclcpp::shutdown();
  return 0;
}
