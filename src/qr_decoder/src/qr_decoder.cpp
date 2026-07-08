#include <memory>
#include <string>

#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/opencv.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "zbar.h"

class QrDecoder : public rclcpp::Node {
 public:
  QrDecoder() : Node("qr_decoder") {
    image_topic_ = declare_parameter<std::string>("image_topic", "/image");
    output_topic_ = declare_parameter<std::string>("output_topic", "/sign");
    publish_duplicates_ = declare_parameter<bool>("publish_duplicates", false);

    scanner_.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 1);
    publisher_ = create_publisher<std_msgs::msg::String>(output_topic_, 10);
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, 10,
        std::bind(&QrDecoder::imageCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "qr_decoder started: %s -> %s", image_topic_.c_str(),
                output_topic_.c_str());
  }

 private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    cv::Mat frame;
    if (msg->encoding == "rgb8") {
      cv::Mat rgb(msg->height, msg->width, CV_8UC3,
                  const_cast<unsigned char *>(msg->data.data()), msg->step);
      cv::cvtColor(rgb, frame, cv::COLOR_RGB2BGR);
    } else if (msg->encoding == "bgr8") {
      frame = cv::Mat(msg->height, msg->width, CV_8UC3,
                      const_cast<unsigned char *>(msg->data.data()), msg->step);
    } else if (msg->encoding == "mono8" || msg->encoding == "8UC1") {
      frame = cv::Mat(msg->height, msg->width, CV_8UC1,
                      const_cast<unsigned char *>(msg->data.data()), msg->step);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Unsupported image encoding for QR decode: %s",
                           msg->encoding.c_str());
      return;
    }

    cv::Mat gray;
    if (frame.channels() == 1) {
      gray = frame;
    } else {
      cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    }

    zbar::Image zbar_image(gray.cols, gray.rows, "Y800", gray.data,
                           gray.step * gray.rows);
    const int result_count = scanner_.scan(zbar_image);
    if (result_count <= 0) {
      zbar_image.set_data(nullptr, 0);
      return;
    }

    for (auto symbol = zbar_image.symbol_begin(); symbol != zbar_image.symbol_end();
         ++symbol) {
      const std::string payload = symbol->get_data();
      if (!publish_duplicates_ && payload == last_payload_) {
        continue;
      }

      auto output = std_msgs::msg::String();
      output.data = payload;
      publisher_->publish(output);
      last_payload_ = payload;
      RCLCPP_INFO(get_logger(), "Published QR data: %s", payload.c_str());
    }

    zbar_image.set_data(nullptr, 0);
  }

  std::string image_topic_;
  std::string output_topic_;
  std::string last_payload_;
  bool publish_duplicates_ = false;
  zbar::ImageScanner scanner_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QrDecoder>());
  rclcpp::shutdown();
  return 0;
}
