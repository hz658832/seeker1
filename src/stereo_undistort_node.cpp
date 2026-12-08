// Rectifies a pair of omni (fisheye) cameras into a virtual pinhole stereo
// pair matching the on-device disparity geometry.
//
// Topics (remap them in the launch file):
//   sub  raw/first/image, raw/second/image          sensor_msgs/Image
//   pub  rect/first/image, rect/second/image        sensor_msgs/Image
//   pub  rect/first/camera_info, rect/second/camera_info

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <memory>
#include <string>
#include <vector>

#include "kalibr_camera.hpp"

namespace seeker
{

namespace
{

geometry_msgs::msg::TransformStamped toTransformMsg(
  const Eigen::Isometry3d & T, const std::string & parent, const std::string & child,
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = T.translation().x();
  t.transform.translation.y = T.translation().y();
  t.transform.translation.z = T.translation().z();
  const Eigen::Quaterniond q(T.linear());
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();
  return t;
}

}  // namespace

class StereoUndistortNode : public rclcpp::Node
{
public:
  explicit StereoUndistortNode(const rclcpp::NodeOptions & options)
  : Node("stereo_undistort", options)
  {
    const auto calib_file = declare_parameter<std::string>("calib_file", "");
    const auto first_ns = declare_parameter<std::string>("first_camera_namespace", "cam0");
    const auto second_ns = declare_parameter<std::string>("second_camera_namespace", "cam1");
    first_frame_ = declare_parameter<std::string>("first_output_frame", "first_camera_rect");
    second_frame_ = declare_parameter<std::string>("second_output_frame", "second_camera_rect");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu");
    const bool publish_tf = declare_parameter<bool>("publish_tf", true);
    const bool publish_input_tf = declare_parameter<bool>("publish_input_tf", true);
    process_every_nth_frame_ = declare_parameter<int>("process_every_nth_frame", 1);
    const int queue_size = declare_parameter<int>("queue_size", 10);
    // Virtual pinhole output camera. The defaults match the geometry the
    // Seeker computes its disparity in (640x480, f = 320).
    out_width_ = declare_parameter<int>("output_width", 640);
    out_height_ = declare_parameter<int>("output_height", 480);
    out_fx_ = declare_parameter<double>("output_fx", 320.0);
    out_fy_ = declare_parameter<double>("output_fy", 0.0);  // <= 0: same as fx
    out_cx_ = declare_parameter<double>("output_cx", -1.0);  // < 0: width / 2
    out_cy_ = declare_parameter<double>("output_cy", -1.0);  // < 0: height / 2
    if (out_fy_ <= 0.0) {out_fy_ = out_fx_;}
    if (out_cx_ < 0.0) {out_cx_ = out_width_ / 2.0;}
    if (out_cy_ < 0.0) {out_cy_ = out_height_ / 2.0;}

    if (calib_file.empty()) {
      throw std::runtime_error("parameter 'calib_file' (Kalibr camchain yaml) is required");
    }
    const auto cams = loadKalibrCameras(calib_file);
    if (!cams.count(first_ns) || !cams.count(second_ns)) {
      throw std::runtime_error(
              "camera '" + first_ns + "' or '" + second_ns + "' missing in " + calib_file);
    }
    first_cam_ = cams.at(first_ns);
    second_cam_ = cams.at(second_ns);
    rect_ = computeStereoRectification(first_cam_, second_cam_);
    RCLCPP_INFO(
      get_logger(), "Rectifying %s/%s -> %dx%d f=%.1f, baseline %.4f m",
      first_ns.c_str(), second_ns.c_str(), out_width_, out_height_, out_fx_, rect_.baseline);

    if (publish_tf) {
      tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
      std::vector<geometry_msgs::msg::TransformStamped> tfs;
      const auto stamp = now();
      tfs.push_back(toTransformMsg(rect_.T_imu_first_rect, imu_frame_, first_frame_, stamp));
      if (second_frame_ != first_frame_) {
        tfs.push_back(toTransformMsg(rect_.T_imu_second_rect, imu_frame_, second_frame_, stamp));
      }
      if (publish_input_tf) {
        tfs.push_back(toTransformMsg(first_cam_.T_imu_cam(), imu_frame_, first_ns, stamp));
        tfs.push_back(toTransformMsg(second_cam_.T_imu_cam(), imu_frame_, second_ns, stamp));
      }
      tf_broadcaster_->sendTransform(tfs);
    }

    first_info_ = makeCameraInfo(first_frame_, 0.0);
    second_info_ = makeCameraInfo(second_frame_, -out_fx_ * rect_.baseline);

    const rclcpp::QoS qos(queue_size);
    // image_transport adds <topic>/compressed etc. It does not apply remaps to
    // those sub-topics, so pass it the already remapped (resolved) name.
    auto image_qos = rmw_qos_profile_default;
    image_qos.depth = queue_size;
    const auto topics = get_node_topics_interface();
    first_image_pub_ = image_transport::create_publisher(
      this, topics->resolve_topic_name("rect/first/image"), image_qos);
    second_image_pub_ = image_transport::create_publisher(
      this, topics->resolve_topic_name("rect/second/image"), image_qos);
    first_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("rect/first/camera_info", qos);
    second_info_pub_ =
      create_publisher<sensor_msgs::msg::CameraInfo>("rect/second/camera_info", qos);

    auto sub_qos = rmw_qos_profile_default;
    sub_qos.depth = queue_size;
    first_sub_.subscribe(this, "raw/first/image", sub_qos);
    second_sub_.subscribe(this, "raw/second/image", sub_qos);
    sync_ = std::make_shared<Sync>(SyncPolicy(queue_size), first_sub_, second_sub_);
    sync_->registerCallback(
      std::bind(
        &StereoUndistortNode::imagesCallback, this, std::placeholders::_1,
        std::placeholders::_2));
  }

private:
  using Image = sensor_msgs::msg::Image;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;
  using Sync = message_filters::Synchronizer<SyncPolicy>;

  sensor_msgs::msg::CameraInfo makeCameraInfo(const std::string & frame, double Tx) const
  {
    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = frame;
    info.width = out_width_;
    info.height = out_height_;
    info.distortion_model = "plumb_bob";
    info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    info.k = {out_fx_, 0.0, out_cx_, 0.0, out_fy_, out_cy_, 0.0, 0.0, 1.0};
    info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.p = {out_fx_, 0.0, out_cx_, Tx, 0.0, out_fy_, out_cy_, 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
  }

  // Builds the remap tables from the rectified image into one input camera.
  void buildMap(
    const KalibrCamera & cam_calib, const Eigen::Matrix3d & R_cam_rect, int in_w, int in_h,
    cv::Mat * map1, cv::Mat * map2) const
  {
    const KalibrCamera cam = cam_calib.scaledTo(in_w, in_h);
    cv::Mat mx(out_height_, out_width_, CV_32FC1);
    cv::Mat my(out_height_, out_width_, CV_32FC1);
    for (int v = 0; v < out_height_; ++v) {
      float * px = mx.ptr<float>(v);
      float * py = my.ptr<float>(v);
      for (int u = 0; u < out_width_; ++u) {
        const Eigen::Vector3d ray((u - out_cx_) / out_fx_, (v - out_cy_) / out_fy_, 1.0);
        double iu, iv;
        if (cam.project(R_cam_rect * ray, &iu, &iv)) {
          px[u] = static_cast<float>(iu);
          py[u] = static_cast<float>(iv);
        } else {
          px[u] = -1.0f;
          py[u] = -1.0f;
        }
      }
    }
    cv::convertMaps(mx, my, *map1, *map2, CV_16SC2);
  }

  std::unique_ptr<Image> rectify(
    const Image::ConstSharedPtr & msg, const cv::Mat & map1, const cv::Mat & map2,
    const std::string & frame) const
  {
    const auto in = cv_bridge::toCvShare(msg);
    auto out = std::make_unique<Image>();
    out->header.stamp = msg->header.stamp;
    out->header.frame_id = frame;
    out->height = out_height_;
    out->width = out_width_;
    out->encoding = msg->encoding;
    out->is_bigendian = msg->is_bigendian;
    out->step = static_cast<uint32_t>(out_width_ * in->image.elemSize());
    out->data.resize(static_cast<size_t>(out->step) * out_height_);
    cv::Mat dst(out_height_, out_width_, in->image.type(), out->data.data(), out->step);
    cv::remap(in->image, dst, map1, map2, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    return out;
  }

  void imagesCallback(const Image::ConstSharedPtr & first, const Image::ConstSharedPtr & second)
  {
    if (process_every_nth_frame_ > 1 && (frame_counter_++ % process_every_nth_frame_) != 0) {
      return;
    }
    try {
      if (first->width != first_in_w_ || first->height != first_in_h_) {
        buildMap(
          first_cam_, rect_.R_first_rect, first->width, first->height, &first_map1_,
          &first_map2_);
        first_in_w_ = first->width;
        first_in_h_ = first->height;
      }
      if (second->width != second_in_w_ || second->height != second_in_h_) {
        buildMap(
          second_cam_, rect_.R_second_rect, second->width, second->height, &second_map1_,
          &second_map2_);
        second_in_w_ = second->width;
        second_in_h_ = second->height;
      }

      auto first_out = rectify(first, first_map1_, first_map2_, first_frame_);
      auto second_out = rectify(second, second_map1_, second_map2_, second_frame_);

      auto first_info = std::make_unique<sensor_msgs::msg::CameraInfo>(first_info_);
      first_info->header.stamp = first->header.stamp;
      auto second_info = std::make_unique<sensor_msgs::msg::CameraInfo>(second_info_);
      second_info->header.stamp = second->header.stamp;

      first_info_pub_->publish(std::move(first_info));
      second_info_pub_->publish(std::move(second_info));
      first_image_pub_.publish(std::move(first_out));
      second_image_pub_.publish(std::move(second_out));
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OpenCV: %s", e.what());
    }
  }

  KalibrCamera first_cam_, second_cam_;
  StereoRectification rect_;
  std::string first_frame_, second_frame_, imu_frame_;
  int out_width_, out_height_;
  double out_fx_, out_fy_, out_cx_, out_cy_;
  int process_every_nth_frame_;
  uint64_t frame_counter_ = 0;

  uint32_t first_in_w_ = 0, first_in_h_ = 0, second_in_w_ = 0, second_in_h_ = 0;
  cv::Mat first_map1_, first_map2_, second_map1_, second_map2_;
  sensor_msgs::msg::CameraInfo first_info_, second_info_;

  message_filters::Subscriber<Image> first_sub_, second_sub_;
  std::shared_ptr<Sync> sync_;
  image_transport::Publisher first_image_pub_, second_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr first_info_pub_, second_info_pub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
};

}  // namespace seeker

RCLCPP_COMPONENTS_REGISTER_NODE(seeker::StereoUndistortNode)
