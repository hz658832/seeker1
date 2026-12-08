// Converts a stereo_msgs/DisparityImage into a depth image using the focal
// length and baseline carried in the message: depth = f * T / d.
//
// Topics: sub disparity (stereo_msgs/DisparityImage)
//         pub depth_image (sensor_msgs/Image, 32FC1 metres or 16UC1 millimetres)

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>

#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>

namespace seeker
{

class DisparityToDepthNode : public rclcpp::Node
{
public:
  explicit DisparityToDepthNode(const rclcpp::NodeOptions & options)
  : Node("disparity_to_depth", options)
  {
    min_depth_ = declare_parameter<double>("min_depth", 0.0);
    max_depth_ = declare_parameter<double>("max_depth", 0.0);  // <= 0: unlimited
    const auto encoding = declare_parameter<std::string>("output_encoding", "32FC1");
    if (encoding == "32FC1") {
      output_mm_ = false;
    } else if (encoding == "16UC1") {
      output_mm_ = true;
    } else {
      throw std::runtime_error("output_encoding must be 32FC1 (metres) or 16UC1 (millimetres)");
    }
    const int queue_size = declare_parameter<int>("queue_size", 10);

    auto pub_qos = rmw_qos_profile_default;
    pub_qos.depth = queue_size;
    pub_ = image_transport::create_publisher(
      this, get_node_topics_interface()->resolve_topic_name("depth_image"), pub_qos);
    sub_ = create_subscription<stereo_msgs::msg::DisparityImage>(
      "disparity", rclcpp::QoS(queue_size),
      [this](stereo_msgs::msg::DisparityImage::ConstSharedPtr msg) {disparityCallback(msg);});
  }

private:
  void disparityCallback(const stereo_msgs::msg::DisparityImage::ConstSharedPtr & msg)
  {
    const auto & dimg = msg->image;
    if (dimg.encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Unsupported disparity encoding '%s' (need 32FC1)",
        dimg.encoding.c_str());
      return;
    }
    const double fT = static_cast<double>(msg->f) * msg->t;
    if (!(fT > 0.0)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Invalid disparity f (%f) or T (%f)", msg->f, msg->t);
      return;
    }
    const float min_d = std::max(msg->min_disparity, 1e-6f);
    const float max_d = msg->max_disparity > msg->min_disparity ?
      msg->max_disparity : std::numeric_limits<float>::infinity();

    auto out = std::make_unique<sensor_msgs::msg::Image>();
    out->header = msg->header;
    out->height = dimg.height;
    out->width = dimg.width;
    out->is_bigendian = false;
    out->encoding = output_mm_ ? sensor_msgs::image_encodings::TYPE_16UC1 :
      sensor_msgs::image_encodings::TYPE_32FC1;
    out->step = dimg.width * (output_mm_ ? sizeof(uint16_t) : sizeof(float));
    out->data.resize(static_cast<size_t>(out->step) * out->height);

    const float bad = std::numeric_limits<float>::quiet_NaN();
    for (uint32_t v = 0; v < dimg.height; ++v) {
      const float * d = reinterpret_cast<const float *>(&dimg.data[v * dimg.step]);
      uint8_t * row = &out->data[v * out->step];
      for (uint32_t u = 0; u < dimg.width; ++u) {
        float z = bad;
        if (std::isfinite(d[u]) && d[u] >= min_d && d[u] <= max_d) {
          z = static_cast<float>(fT / d[u]);
          if (z < min_depth_ || (max_depth_ > 0.0 && z > max_depth_)) {
            z = bad;
          }
        }
        if (output_mm_) {
          const uint16_t mm = std::isfinite(z) ?
            static_cast<uint16_t>(std::min(z * 1000.0f, 65535.0f)) : 0;
          std::memcpy(row + u * sizeof(uint16_t), &mm, sizeof(mm));
        } else {
          std::memcpy(row + u * sizeof(float), &z, sizeof(z));
        }
      }
    }
    pub_.publish(std::move(out));
  }

  double min_depth_, max_depth_;
  bool output_mm_ = false;
  rclcpp::Subscription<stereo_msgs::msg::DisparityImage>::SharedPtr sub_;
  image_transport::Publisher pub_;
};

}  // namespace seeker

RCLCPP_COMPONENTS_REGISTER_NODE(seeker::DisparityToDepthNode)
