// Stitches the four Seeker fisheye cameras into one panoramic / bird's-eye view.
//
// concat_method
//   0  simple cylindrical 360 panorama (nearest camera, visible seams, cheapest)
//   1  blended bird's-eye view of the ground plane
//        bev_ground_height: ground z in the IMU frame (m), e.g. -1.0
//        bev_fx:            focal length (px) of the virtual top-down camera
//   2  blended cylindrical 360 panorama
//   3  blended stereographic ("720" / little planet) panorama, nadir at centre
//
// blend_weight (methods 1-3): 0 = average all overlapping cameras (ghosting),
//   towards 1 = narrower blend band, 1 = hard seams. ~0.4-0.7 works well.
// pano_radius (methods 2, 3): distance in centimetres of the virtual sphere the
//   panorama is projected onto. Objects at about this distance stitch without
//   ghosting; set it to the typical scene distance.
//
// Topics: sub raw/{first,second,third,fourth}/image, pub rect/image

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "kalibr_camera.hpp"

namespace seeker
{

class ImageConcatNode : public rclcpp::Node
{
public:
  static constexpr int kNumCameras = 4;

  explicit ImageConcatNode(const rclcpp::NodeOptions & options)
  : Node("image_concat", options)
  {
    const auto calib_file = declare_parameter<std::string>("calib_file", "");
    const std::array<std::string, kNumCameras> ns = {
      declare_parameter<std::string>("first_camera_namespace", "cam0"),
      declare_parameter<std::string>("second_camera_namespace", "cam1"),
      declare_parameter<std::string>("third_camera_namespace", "cam2"),
      declare_parameter<std::string>("fourth_camera_namespace", "cam3"),
    };
    process_every_nth_frame_ = declare_parameter<int>("process_every_nth_frame", 1);
    const int queue_size = declare_parameter<int>("queue_size", 10);
    method_ = declare_parameter<int>("concat_method", 3);
    width_ = declare_parameter<int>("concat_width", 640);
    height_ = declare_parameter<int>("concat_height", 640);
    blend_weight_ = declare_parameter<double>("blend_weight", 0.4);
    pano_radius_ = declare_parameter<double>("pano_radius", 300.0);
    bev_ground_height_ = declare_parameter<double>("bev_ground_height", -1.5);
    bev_fx_ = declare_parameter<double>("bev_fx", 100.0);
    // Stereographic view: radius (px) of the horizon circle, <= 0 for auto.
    horizon_radius_ = declare_parameter<double>("horizon_radius", 0.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu");

    if (method_ < 0 || method_ > 3) {
      throw std::runtime_error("concat_method must be 0, 1, 2 or 3");
    }
    if (width_ <= 0 || height_ <= 0) {
      throw std::runtime_error("concat_width / concat_height must be positive");
    }
    if (calib_file.empty()) {
      throw std::runtime_error("parameter 'calib_file' (Kalibr camchain yaml) is required");
    }
    const auto cams = loadKalibrCameras(calib_file);
    for (int i = 0; i < kNumCameras; ++i) {
      if (!cams.count(ns[i])) {
        throw std::runtime_error("camera '" + ns[i] + "' missing in " + calib_file);
      }
      cams_[i] = cams.at(ns[i]);
    }
    RCLCPP_INFO(
      get_logger(), "Concat method %d, %dx%d, blend_weight %.2f", method_, width_, height_,
      blend_weight_);

    auto sub_qos = rmw_qos_profile_default;
    sub_qos.depth = queue_size;
    pub_ = image_transport::create_publisher(
      this, get_node_topics_interface()->resolve_topic_name("rect/image"), sub_qos);
    const std::array<const char *, kNumCameras> topics = {
      "raw/first/image", "raw/second/image", "raw/third/image", "raw/fourth/image"};
    for (int i = 0; i < kNumCameras; ++i) {
      subs_[i].subscribe(this, topics[i], sub_qos);
    }
    sync_ = std::make_shared<Sync>(SyncPolicy(queue_size), subs_[0], subs_[1], subs_[2], subs_[3]);
    sync_->registerCallback(
      std::bind(
        &ImageConcatNode::imagesCallback, this, std::placeholders::_1, std::placeholders::_2,
        std::placeholders::_3, std::placeholders::_4));
  }

private:
  using Image = sensor_msgs::msg::Image;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image, Image, Image>;
  using Sync = message_filters::Synchronizer<SyncPolicy>;

  // Output pixel -> 3D target in the IMU frame (z up, y forward, x right).
  // `is_direction` marks rays at infinity (only the rotation is applied).
  bool targetForPixel(int u, int v, Eigen::Vector3d * p, bool * is_direction) const
  {
    const double uc = u + 0.5, vc = v + 0.5;
    Eigen::Vector3d ray;
    switch (method_) {
      case 1: {  // bird's-eye view of the plane z = bev_ground_height
          const double h = std::abs(bev_ground_height_);
          *p = Eigen::Vector3d(
            (uc - width_ / 2.0) / bev_fx_ * h, (height_ / 2.0 - vc) / bev_fx_ * h,
            bev_ground_height_);
          *is_direction = false;
          return true;
        }
      case 0:
      case 2: {  // cylinder: 360 deg horizontally, forward at the centre column
          const double az = uc / width_ * 2.0 * M_PI - M_PI;
          const double f = width_ / (2.0 * M_PI);
          ray = Eigen::Vector3d(std::sin(az), std::cos(az), (height_ / 2.0 - vc) / f);
          break;
        }
      case 3: {  // stereographic projection from the zenith, forward at the top
          const double dx = uc - width_ / 2.0, dy = vc - height_ / 2.0;
          const double r = std::hypot(dx, dy);
          const double R = horizon_radius_ > 0.0 ? horizon_radius_ : std::min(width_, height_) / 5.0;
          const double alpha = 2.0 * std::atan(r / R);  // angle from the nadir
          const double az = std::atan2(dx, -dy);
          ray = Eigen::Vector3d(
            std::sin(alpha) * std::sin(az), std::sin(alpha) * std::cos(az), -std::cos(alpha));
          break;
        }
      default:
        return false;
    }
    if (method_ == 0) {
      *p = ray.normalized();
      *is_direction = true;
    } else {
      *p = ray.normalized() * (pano_radius_ / 100.0);
      *is_direction = false;
    }
    return true;
  }

  void buildMaps(const std::array<cv::Size, kNumCameras> & in_sizes)
  {
    std::array<KalibrCamera, kNumCameras> cams;
    std::array<cv::Mat, kNumCameras> mx, my;
    for (int i = 0; i < kNumCameras; ++i) {
      cams[i] = cams_[i].scaledTo(in_sizes[i].width, in_sizes[i].height);
      mx[i] = cv::Mat(height_, width_, CV_32FC1, cv::Scalar(-1.0f));
      my[i] = cv::Mat(height_, width_, CV_32FC1, cv::Scalar(-1.0f));
      weights_[i] = cv::Mat(height_, width_, CV_32FC1, cv::Scalar(0.0f));
    }
    // Hard seams for method 0 or blend_weight >= 1.
    const bool hard = method_ == 0 || blend_weight_ >= 1.0;
    const double bw = std::max(0.0, blend_weight_);

    for (int v = 0; v < height_; ++v) {
      for (int u = 0; u < width_; ++u) {
        Eigen::Vector3d p;
        bool is_direction = false;
        if (!targetForPixel(u, v, &p, &is_direction)) {
          continue;
        }
        std::array<double, kNumCameras> score;
        std::array<bool, kNumCameras> valid;
        double best = -1.0;
        int best_i = -1;
        for (int i = 0; i < kNumCameras; ++i) {
          const Eigen::Vector3d pc =
            is_direction ? Eigen::Vector3d(cams[i].T_cam_imu.linear() * p) : cams[i].T_cam_imu * p;
          double iu, iv;
          valid[i] = cams[i].project(pc, &iu, &iv);
          if (!valid[i]) {
            continue;
          }
          mx[i].at<float>(v, u) = static_cast<float>(iu);
          my[i].at<float>(v, u) = static_cast<float>(iv);
          // Prefer the camera that sees the point closest to its optical axis.
          score[i] = 0.5 * (pc.normalized().z() + 1.0);
          if (score[i] > best) {
            best = score[i];
            best_i = i;
          }
        }
        if (best_i < 0) {
          continue;
        }
        if (hard) {
          weights_[best_i].at<float>(v, u) = 1.0f;
          continue;
        }
        std::array<double, kNumCameras> w{};
        double sum = 0.0;
        for (int i = 0; i < kNumCameras; ++i) {
          if (valid[i]) {
            w[i] = std::max(0.0, score[i] - bw * best);
            sum += w[i];
          }
        }
        if (sum <= 1e-12) {
          weights_[best_i].at<float>(v, u) = 1.0f;
          continue;
        }
        for (int i = 0; i < kNumCameras; ++i) {
          weights_[i].at<float>(v, u) = static_cast<float>(w[i] / sum);
        }
      }
    }
    for (int i = 0; i < kNumCameras; ++i) {
      cv::convertMaps(mx[i], my[i], map1_[i], map2_[i], CV_16SC2);
      used_[i] = cv::countNonZero(weights_[i]) > 0;
    }
    in_sizes_ = in_sizes;
    maps_ready_ = true;
  }

  void imagesCallback(
    const Image::ConstSharedPtr & m0, const Image::ConstSharedPtr & m1,
    const Image::ConstSharedPtr & m2, const Image::ConstSharedPtr & m3)
  {
    if (process_every_nth_frame_ > 1 && (frame_counter_++ % process_every_nth_frame_) != 0) {
      return;
    }
    const std::array<Image::ConstSharedPtr, kNumCameras> msgs = {m0, m1, m2, m3};
    try {
      std::array<cv_bridge::CvImageConstPtr, kNumCameras> imgs;
      std::array<cv::Size, kNumCameras> sizes;
      for (int i = 0; i < kNumCameras; ++i) {
        imgs[i] = cv_bridge::toCvShare(msgs[i], sensor_msgs::image_encodings::BGR8);
        sizes[i] = imgs[i]->image.size();
      }
      if (!maps_ready_ || sizes != in_sizes_) {
        RCLCPP_INFO(get_logger(), "Building concat maps...");
        buildMaps(sizes);
        RCLCPP_INFO(get_logger(), "Concat maps ready");
      }

      cv::Mat acc(height_, width_, CV_32FC3, cv::Scalar::all(0));
      cv::Mat warped, warped_f, w3;
      for (int i = 0; i < kNumCameras; ++i) {
        if (!used_[i]) {
          continue;
        }
        cv::remap(
          imgs[i]->image, warped, map1_[i], map2_[i], cv::INTER_LINEAR, cv::BORDER_CONSTANT);
        warped.convertTo(warped_f, CV_32FC3);
        cv::Mat ch[] = {weights_[i], weights_[i], weights_[i]};
        cv::merge(ch, 3, w3);
        cv::accumulateProduct(warped_f, w3, acc);
      }

      auto out = std::make_unique<Image>();
      out->header.stamp = m0->header.stamp;
      out->header.frame_id = frame_id_;
      out->height = height_;
      out->width = width_;
      out->encoding = sensor_msgs::image_encodings::BGR8;
      out->step = width_ * 3;
      out->data.resize(static_cast<size_t>(out->step) * height_);
      cv::Mat dst(height_, width_, CV_8UC3, out->data.data(), out->step);
      acc.convertTo(dst, CV_8UC3);
      pub_.publish(std::move(out));
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OpenCV: %s", e.what());
    }
  }

  std::array<KalibrCamera, kNumCameras> cams_;
  int method_, width_, height_;
  double blend_weight_, pano_radius_, bev_ground_height_, bev_fx_, horizon_radius_;
  std::string frame_id_;
  int process_every_nth_frame_;
  uint64_t frame_counter_ = 0;

  bool maps_ready_ = false;
  std::array<cv::Size, kNumCameras> in_sizes_;
  std::array<cv::Mat, kNumCameras> map1_, map2_, weights_;
  std::array<bool, kNumCameras> used_{};

  std::array<message_filters::Subscriber<Image>, kNumCameras> subs_;
  std::shared_ptr<Sync> sync_;
  image_transport::Publisher pub_;
};

}  // namespace seeker

RCLCPP_COMPONENTS_REGISTER_NODE(seeker::ImageConcatNode)
