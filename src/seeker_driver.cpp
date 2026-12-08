#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include "seeker.hpp"

namespace seeker {

// Seeker driver. Built as a component (seeker::SeekerNode) so it can share a
// container with the processing nodes (intra-process, no image copies), and
// as the standalone executable `seeker_node`.
class SeekerNode : public rclcpp::Node {
public:
  explicit SeekerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
  : Node("seeker_node", options) {
    // 参数声明与获取
    declare_parameter("pub_disparity_img", false);
    declare_parameter("pub_disparity", true);
    declare_parameter("pub_imu", true);
    declare_parameter("time_sync", true);
    declare_parameter("imu_link", "imu_link");
    declare_parameter("imu_topic", "imu_data_raw");

    pub_disparity_img_ = get_parameter("pub_disparity_img").as_bool();
    pub_disparity_ = get_parameter("pub_disparity").as_bool();
    pub_imu_ = get_parameter("pub_imu").as_bool();
    time_sync_ = get_parameter("time_sync").as_bool();
    imu_link_ = get_parameter("imu_link").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();

    // 初始化设备
    std::vector<seeker_device_t> devices = seek_.find_devices();
    if (devices.empty()) {
      RCLCPP_ERROR(get_logger(), "No Seeker Devices Found");
      return;
    }
    seek_.open(devices[0]);
    opened_ = true;

    // 获取设备信息
    seek_.get_dev_info(sdev_);

    // 初始化发布者
    const std::vector<std::string> image_topics = {
        "/fisheye/left/image_raw",
        "/fisheye/right/image_raw",
        "/fisheye/bright/image_raw",
        "/fisheye/bleft/image_raw",
    };
    const std::vector<std::string> depth_topics = {
      "front/disparity/image_raw",
      "right/disparity/image_raw",
      "back/disparity/image_raw",
      "left/disparity/image_raw"
    };
    const std::vector<std::string> disparity_topics = {
      "front/disparity",
      "right/disparity",
      "back/disparity",
      "left/disparity"
    };

    compressed_image_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("all/compressed", 10);

    // Image topics go through image_transport, so every raw topic also gets
    // <topic>/compressed (JPEG/PNG), <topic>/compressedDepth, ... siblings.
    // Those are only encoded while someone subscribes to them. Names are
    // resolved first so remaps also move the transport sub-topics.
    auto image_qos = rmw_qos_profile_default;
    image_qos.depth = 10;

    // 图像发布者
    for (size_t i = 0; i < sdev_.dev_info.rgb_camera_number && i < image_topics.size(); ++i) {
      image_pubs_.push_back(image_transport::create_publisher(this, get_node_topics_interface()->resolve_topic_name(image_topics[i]), image_qos));
    }

    // 深度和视差发布者
    for (size_t i = 0; i < sdev_.dev_info.depth_camera_number && i < depth_topics.size(); ++i) {
      if (pub_disparity_img_) {
        depth_pubs_.push_back(image_transport::create_publisher(this, get_node_topics_interface()->resolve_topic_name(depth_topics[i]), image_qos));
      }
      if (pub_disparity_) {
        disparity_pubs_.push_back(create_publisher<stereo_msgs::msg::DisparityImage>(disparity_topics[i], 10));
      }
    }

    // IMU发布者
    if (pub_imu_) {
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 200);
    }

    // 设置回调 (after the publishers exist, the device threads call these)
    seek_.set_event_callback([this](auto&& ph, auto&& e) { onEvent(ph, e); });
    seek_.set_mjpeg_callback([this](auto&& ph, auto&& d, auto&& l) { onMjpeg(ph, d, l); });
    seek_.set_depth_callback([this](auto&& ph, auto&& d, auto&& l) { onDepth(ph, d, l); });
    if (time_sync_) {
      seek_.set_timer_callback([this](auto&& tg, auto&& ts) { return onTimer(tg, ts); });
    }

    // 启动设备流
    seek_.start_event_stream();
    seek_.start_image_stream();
    seek_.start_depth_stream();
  }

  ~SeekerNode() override {
    if (!opened_) {
      return;
    }
    seek_.stop_event_stream();
    seek_.stop_image_stream();
    seek_.stop_depth_stream();
    seek_.close();
  }

private:
  void onDepth(const event_header_t& eheader, const uint8_t* data, int len) {
    (void)len;
    const int depth_camera_number = sdev_.dev_info.depth_camera_number;
    const int height = sdev_.dev_info.depth_resolution_height / depth_camera_number;
    const int width = sdev_.dev_info.depth_resolution_width;

    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(eheader.sec, eheader.nsec);

    for (int i = 0; i < depth_camera_number; ++i) {
      const cv::Mat image(height, width, CV_16UC1, const_cast<uint8_t*>(data) + i * height * width * 2);
      header.frame_id = "depth" + std::to_string(i);

      // 发布视差图像
      if (static_cast<size_t>(i) < depth_pubs_.size()) {
        auto img_msg = std::make_unique<sensor_msgs::msg::Image>();
        cv_bridge::CvImage(header, "16UC1", image).toImageMsg(*img_msg);
        depth_pubs_[i].publish(std::move(img_msg));
      }

      // 发布视差消息
      if (static_cast<size_t>(i) < disparity_pubs_.size()) {
        const int DPP = 256/4;
        const double inv_dpp = 1.0 / DPP;
        auto disparity_msg = std::make_unique<stereo_msgs::msg::DisparityImage>();

        // 设置视差图像
        auto& dimage = disparity_msg->image;
        dimage.header = header;
        dimage.height = image.rows;
        dimage.width = image.cols;
        dimage.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
        dimage.step = dimage.width * sizeof(float);
        dimage.data.resize(dimage.step * dimage.height);

        cv::Mat_<float> dmat(image.rows, image.cols,
                            reinterpret_cast<float*>(dimage.data.data()));
        image.convertTo(dmat, CV_32F, inv_dpp, 0);
        // The device marks invalid pixels with 0xFFFF (= 1023.98 px). Per the
        // DisparityImage convention values below min_disparity are invalid, so
        // set them to -1; otherwise consumers such as stereo_image_proc turn
        // every invalid pixel into a bogus point ~1.4 cm from the camera.
        dmat.setTo(-1.0f, image == 0xFFFF);

        // 设置视差参数
        disparity_msg->f = 320.0;
        disparity_msg->t = 0.04625;
        disparity_msg->min_disparity = 0.0;
        disparity_msg->max_disparity = 192;
        disparity_msg->delta_d = inv_dpp;
        disparity_msg->header = header;

        disparity_pubs_[i]->publish(std::move(disparity_msg));
      }
    }
  }

  void onEvent(const event_header_t& header, const device_event_t& event) {
    if (event.type == EVENT_TYPE_SENSOR_CUSTOM && pub_imu_) {
      auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();
      imu_msg->header.stamp = rclcpp::Time(header.sec, header.nsec);
      imu_msg->header.frame_id = imu_link_;

      imu_msg->angular_velocity.x = event.event.sensor_custom.angular_velocity_x;
      imu_msg->angular_velocity.y = event.event.sensor_custom.angular_velocity_y;
      imu_msg->angular_velocity.z = event.event.sensor_custom.angular_velocity_z;

      imu_msg->linear_acceleration.x = event.event.sensor_custom.linear_acceleration_x;
      imu_msg->linear_acceleration.y = event.event.sensor_custom.linear_acceleration_y;
      imu_msg->linear_acceleration.z = event.event.sensor_custom.linear_acceleration_z;

      imu_pub_->publish(std::move(imu_msg));
    }
  }

  void onImage(const event_header_t& eheader, const cv::Mat& frame) {
    const int cam_num = sdev_.dev_info.rgb_camera_number;
    const int h = frame.rows / cam_num;
    const int w = frame.cols;

    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(eheader.sec, eheader.nsec);

    for (int i = 0; i < cam_num && static_cast<size_t>(i) < image_pubs_.size(); i++) {
      header.frame_id = "cam" + std::to_string(i);
      auto img_msg = std::make_unique<sensor_msgs::msg::Image>();
      cv_bridge::CvImage(header, "bgr8", frame(cv::Rect(0, i * h, w, h))).toImageMsg(*img_msg);
      image_pubs_[i].publish(std::move(img_msg));
    }
  }

  void onMjpeg(const event_header_t& pheader, const uint8_t* data, int len) {
    // publish compressed img
    if (compressed_image_pub_->get_subscription_count() > 0 ||
        compressed_image_pub_->get_intra_process_subscription_count() > 0) {
      auto compressed = std::make_unique<sensor_msgs::msg::CompressedImage>();
      compressed->header.stamp = rclcpp::Time(pheader.sec, pheader.nsec);
      compressed->format = "jpeg";
      compressed->data.assign(data, data + len);
      compressed_image_pub_->publish(std::move(compressed));
    }

    cv::Mat frame = cv::imdecode(
      cv::Mat(1, len, CV_8UC1, const_cast<uint8_t*>(data)),
      cv::IMREAD_COLOR
    );

    if (!frame.empty()) {
      onImage(pheader, frame);
    }
  }

  bool onTimer(std::pair<uint64_t, uint64_t>& timer_get, std::pair<uint64_t, uint64_t>& timer_set) {
    (void)timer_get;
    auto now = this->now();
    timer_set.first = now.seconds();
    timer_set.second = now.nanoseconds() % 1000000000;
    return true;
  }

  // ROS接口
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  std::vector<image_transport::Publisher> image_pubs_;
  std::vector<image_transport::Publisher> depth_pubs_;
  std::vector<rclcpp::Publisher<stereo_msgs::msg::DisparityImage>::SharedPtr> disparity_pubs_;

  // 设备接口
  SEEKNS::SEEKER seek_;
  seeker_device_t sdev_;
  bool opened_ = false;

  // 参数
  bool pub_disparity_img_;
  bool pub_disparity_;
  bool pub_imu_;
  bool time_sync_;
  std::string imu_link_;
  std::string imu_topic_;
};

}  // namespace seeker

RCLCPP_COMPONENTS_REGISTER_NODE(seeker::SeekerNode)
