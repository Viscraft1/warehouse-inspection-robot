#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "ai_msgs/msg/perception_targets.hpp"
#include "origincar_msg/msg/sign.hpp"

#include "cv_bridge/cv_bridge.h"
#include "opencv2/imgproc.hpp"
#include "opencv2/opencv.hpp"
#include "zbar.h"

#include <algorithm>
#include <exception>
#include <string>

class QrCodeDetection : public rclcpp::Node
{
public:
  QrCodeDetection() : Node("image_subscriber")
  {
    subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/aurora/rgb/image_raw",
      rclcpp::SensorDataQoS(),
      std::bind(&QrCodeDetection::imageCallback, this, std::placeholders::_1));

    sign_com_pub = this->create_publisher<std_msgs::msg::String>("/number", 10);

    switch_branch_pub_ = this->create_publisher<std_msgs::msg::Int32>(
      "route_strategy/switch_branch", 10);

    perception_subscription_ = this->create_subscription<ai_msgs::msg::PerceptionTargets>(
      "/origincar_competition",
      rclcpp::QoS(rclcpp::KeepLast(5)),
      std::bind(&QrCodeDetection::handleAiMsg, this, std::placeholders::_1));

    RCLCPP_WARN(
      this->get_logger(),
      "qr_decoder ready: trigger=/origincar_competition image=/aurora/rgb/image_raw output=/number");

    hasqrcodr = false;
    has_switched_ = false;
  }

private:
  void handleAiMsg(const ai_msgs::msg::PerceptionTargets::SharedPtr msg_ptr)
  {
    for (const auto & target : msg_ptr->targets) {
      if (!target.rois.empty() && target.type == "qr") {
        maxRoi = target.rois[0];
        hasqrcodr = true;
      }
    }
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!hasqrcodr) {
      return;
    }

    try {
      cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
      const cv::Mat frame = cv_ptr->image;

      if (frame.empty()) {
        RCLCPP_ERROR(this->get_logger(), "Received empty /aurora/rgb/image_raw frame.");
        return;
      }

      cv::Rect roi = expandedRoi(maxRoi, frame.cols, frame.rows);
      if (roi.width <= 0 || roi.height <= 0) {
        RCLCPP_WARN(this->get_logger(), "Invalid QR ROI, skip decode.");
        hasqrcodr = false;
        return;
      }

      cv::Mat cropped = frame(roi);
      cv::Mat gray;
      cv::cvtColor(cropped, gray, cv::COLOR_BGR2GRAY);

      double scale = upscaleFactor(gray.cols, gray.rows);
      if (scale > 1.01) {
        cv::resize(gray, gray, cv::Size(), scale, scale, cv::INTER_CUBIC);
      }

      zbar::ImageScanner scanner;
      scanner.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 1);
      scanner.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_X_DENSITY, 3);
      scanner.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_Y_DENSITY, 3);

      zbar::Image zbar_image(gray.cols, gray.rows, "Y800", (uchar *)gray.data, gray.cols * gray.rows);

      int n = scanner.scan(zbar_image);
      if (n > 0) {
        for (zbar::Image::SymbolIterator symbol = zbar_image.symbol_begin();
             symbol != zbar_image.symbol_end(); ++symbol) {
          const std::string qr_code_msg = symbol->get_data();
          RCLCPP_WARN(this->get_logger(), "QR decode success: %s", qr_code_msg.c_str());

          auto sign_com_msg = std_msgs::msg::String();
          sign_com_msg.data = qr_code_msg;

          sign_com_pub->publish(sign_com_msg);
          RCLCPP_INFO(this->get_logger(), "Published QR Data: %s", sign_com_msg.data.c_str());

          if (!has_switched_) {
            publishRouteSwitch(qr_code_msg);
            has_switched_ = true;
          }
        }
      }

      zbar_image.set_data(NULL, 0);
      hasqrcodr = false;
    }
    catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      hasqrcodr = false;
      return;
    }
    catch (const cv::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "OpenCV exception: %s", e.what());
      hasqrcodr = false;
      return;
    }
    catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Standard exception: %s", e.what());
      hasqrcodr = false;
      return;
    }
  }

  void publishRouteSwitch(const std::string & qr_code_msg)
  {
    auto switch_msg = std_msgs::msg::Int32();
    try {
      int qr_number = std::stoi(qr_code_msg);
      switch_msg.data = (qr_number % 2 != 0) ? 1 : -1;
      RCLCPP_INFO(
        this->get_logger(),
        "QR=%d (%s), switching to route_%d!",
        qr_number,
        (qr_number % 2 != 0) ? "odd->clockwise" : "even->counterclockwise",
        switch_msg.data);
    } catch (const std::exception &) {
      switch_msg.data = 1;
      RCLCPP_WARN(
        this->get_logger(),
        "QR '%s' is not a number, default switching to clockwise!",
        qr_code_msg.c_str());
    }

    const int64_t ns = this->now().nanoseconds();
    RCLCPP_INFO(
      this->get_logger(),
      "[TIMESTAMP] switch_branch publishing now: sec=%lld nsec=%lld (%.3f)",
      static_cast<long long>(ns / 1000000000LL),
      static_cast<long long>(ns % 1000000000LL),
      static_cast<double>(ns) / 1e9);

    switch_branch_pub_->publish(switch_msg);
    RCLCPP_INFO(
      this->get_logger(),
      "[TIMESTAMP] switch_branch publish done, msg.data=%d",
      switch_msg.data);
  }

  static cv::Rect expandedRoi(const ai_msgs::msg::Roi & roi, int image_width, int image_height)
  {
    const int x = static_cast<int>(roi.rect.x_offset);
    const int y = static_cast<int>(roi.rect.y_offset);
    const int w = static_cast<int>(roi.rect.width);
    const int h = static_cast<int>(roi.rect.height);

    if (w <= 0 || h <= 0 || image_width <= 0 || image_height <= 0) {
      return cv::Rect();
    }

    const int short_side = std::max(1, std::min(w, h));
    const double margin_ratio = short_side < 70 ? 0.8 : 0.6;
    const int pad_x = std::max(24, static_cast<int>(static_cast<double>(w) * margin_ratio));
    const int pad_y = std::max(24, static_cast<int>(static_cast<double>(h) * margin_ratio));

    const int x0 = clampInt(x - pad_x, 0, image_width - 1);
    const int y0 = clampInt(y - pad_y, 0, image_height - 1);
    const int x1 = clampInt(x + w + pad_x, 1, image_width);
    const int y1 = clampInt(y + h + pad_y, 1, image_height);

    return cv::Rect(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
  }

  static double upscaleFactor(int width, int height)
  {
    const int short_side = std::max(1, std::min(width, height));
    const int long_side = std::max(1, std::max(width, height));
    double scale = 1.0;

    if (short_side < 90) {
      scale = 4.0;
    } else if (short_side < 150) {
      scale = 3.0;
    } else if (short_side < 230) {
      scale = 2.0;
    }

    if (static_cast<double>(long_side) * scale > 1200.0) {
      scale = 1200.0 / static_cast<double>(long_side);
    }

    return std::max(1.0, scale);
  }

  static int clampInt(int value, int low, int high)
  {
    return std::max(low, std::min(value, high));
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<origincar_msg::msg::Sign>::SharedPtr sign_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sign_com_pub;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr switch_branch_pub_;

  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr perception_subscription_;

  ai_msgs::msg::Roi maxRoi;
  bool hasqrcodr;
  bool has_switched_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<QrCodeDetection>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
