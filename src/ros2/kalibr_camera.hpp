// Kalibr camera-chain loading, camera projection and stereo rectification
// geometry shared by the Seeker ROS2 processing components.
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace seeker
{

// One camera of a Kalibr camchain file.
// Supported: camera_model omni (Mei unified) / pinhole,
//            distortion_model radtan / equidistant / none.
struct KalibrCamera
{
  std::string name;
  std::string camera_model = "pinhole";
  std::string distortion_model = "none";
  double xi = 0.0;
  double fu = 0.0, fv = 0.0, pu = 0.0, pv = 0.0;
  std::vector<double> dist;
  int width = 0, height = 0;
  // Maps points expressed in the IMU frame into this camera's frame.
  Eigen::Isometry3d T_cam_imu = Eigen::Isometry3d::Identity();

  Eigen::Isometry3d T_imu_cam() const {return T_cam_imu.inverse();}

  // Returns a copy whose intrinsics are rescaled to another image size.
  KalibrCamera scaledTo(int w, int h) const
  {
    KalibrCamera c = *this;
    if (width <= 0 || height <= 0 || (w == width && h == height)) {
      return c;
    }
    const double sx = static_cast<double>(w) / width;
    const double sy = static_cast<double>(h) / height;
    c.fu *= sx;
    c.pu *= sx;
    c.fv *= sy;
    c.pv *= sy;
    c.width = w;
    c.height = h;
    return c;
  }

  // Projects a 3D point given in the camera frame to pixel coordinates.
  // Returns false if the point is outside the valid region of the model or
  // falls outside the image.
  bool project(const Eigen::Vector3d & p, double * u, double * v) const
  {
    double mx, my;
    if (camera_model == "omni") {
      const double n = p.norm();
      if (n < 1e-12) {
        return false;
      }
      const Eigen::Vector3d s = p / n;
      // Validity region of the unified model (beyond it the mapping folds).
      if (xi > 1.0 ? (s.z() <= -1.0 / xi) : (s.z() <= -xi)) {
        return false;
      }
      const double z = s.z() + xi;
      if (z <= 1e-9) {
        return false;
      }
      mx = s.x() / z;
      my = s.y() / z;
    } else {
      if (p.z() <= 1e-9) {
        return false;
      }
      mx = p.x() / p.z();
      my = p.y() / p.z();
    }

    if (distortion_model == "radtan" && dist.size() >= 4) {
      const double k1 = dist[0], k2 = dist[1], p1 = dist[2], p2 = dist[3];
      const double k3 = dist.size() >= 5 ? dist[4] : 0.0;
      const double x2 = mx * mx, y2 = my * my, xy = mx * my;
      const double r2 = x2 + y2;
      const double radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
      const double dx = 2.0 * p1 * xy + p2 * (r2 + 2.0 * x2);
      const double dy = p1 * (r2 + 2.0 * y2) + 2.0 * p2 * xy;
      mx = mx * radial + dx;
      my = my * radial + dy;
    } else if (distortion_model == "equidistant" && dist.size() >= 4) {
      const double r = std::sqrt(mx * mx + my * my);
      if (r > 1e-12) {
        const double th = std::atan(r);
        const double th2 = th * th;
        const double thd =
          th * (1.0 + th2 * (dist[0] + th2 * (dist[1] + th2 * (dist[2] + th2 * dist[3]))));
        mx *= thd / r;
        my *= thd / r;
      }
    }

    *u = fu * mx + pu;
    *v = fv * my + pv;
    return *u >= 0.0 && *v >= 0.0 && *u <= width - 1.0 && *v <= height - 1.0;
  }
};

namespace detail
{

inline Eigen::Matrix4d yamlToMatrix4d(const YAML::Node & node)
{
  if (!node.IsSequence() || node.size() != 4) {
    throw std::runtime_error("expected a 4x4 matrix");
  }
  Eigen::Matrix4d m;
  for (int r = 0; r < 4; ++r) {
    if (!node[r].IsSequence() || node[r].size() != 4) {
      throw std::runtime_error("expected a 4x4 matrix");
    }
    for (int c = 0; c < 4; ++c) {
      m(r, c) = node[r][c].as<double>();
    }
  }
  return m;
}

inline Eigen::Isometry3d toIsometry(const Eigen::Matrix4d & m)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  // Re-orthonormalise the rotation; Kalibr output is only approximately SO(3).
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
    m.topLeftCorner<3, 3>(), Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d R = svd.matrixU() * svd.matrixV().transpose();
  if (R.determinant() < 0) {
    Eigen::Matrix3d U = svd.matrixU();
    U.col(2) *= -1.0;
    R = U * svd.matrixV().transpose();
  }
  T.linear() = R;
  T.translation() = m.topRightCorner<3, 1>();
  return T;
}

}  // namespace detail

// Loads every camN entry of a Kalibr camchain yaml file, keyed by "camN".
// If a camera has no T_cam_imu it is chained from the previous camera using
// T_cn_cnm1 (same convention as script/3_get_undistort_kalibr_info.py).
inline std::map<std::string, KalibrCamera> loadKalibrCameras(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open calibration file '" + path + "'");
  }
  // Drop an OpenCV style "%YAML:1.0" directive, which yaml-cpp rejects.
  std::stringstream cleaned;
  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("%YAML", 0) == 0) {
      continue;
    }
    cleaned << line << '\n';
  }
  const YAML::Node root = YAML::Load(cleaned.str());

  std::map<std::string, KalibrCamera> cams;
  for (int i = 0;; ++i) {
    const std::string name = "cam" + std::to_string(i);
    const YAML::Node n = root[name];
    if (!n) {
      break;
    }
    KalibrCamera c;
    c.name = name;
    if (n["camera_model"]) {c.camera_model = n["camera_model"].as<std::string>();}
    if (n["distortion_model"]) {c.distortion_model = n["distortion_model"].as<std::string>();}
    if (n["distortion_coeffs"]) {c.dist = n["distortion_coeffs"].as<std::vector<double>>();}

    const auto intr = n["intrinsics"].as<std::vector<double>>();
    if (c.camera_model == "omni") {
      if (intr.size() != 5) {
        throw std::runtime_error(name + ": omni intrinsics must be [xi, fu, fv, pu, pv]");
      }
      c.xi = intr[0];
      c.fu = intr[1];
      c.fv = intr[2];
      c.pu = intr[3];
      c.pv = intr[4];
    } else if (c.camera_model == "pinhole") {
      if (intr.size() != 4) {
        throw std::runtime_error(name + ": pinhole intrinsics must be [fu, fv, pu, pv]");
      }
      c.fu = intr[0];
      c.fv = intr[1];
      c.pu = intr[2];
      c.pv = intr[3];
    } else {
      throw std::runtime_error(name + ": unsupported camera_model '" + c.camera_model + "'");
    }
    const auto res = n["resolution"].as<std::vector<int>>();
    if (res.size() != 2) {
      throw std::runtime_error(name + ": resolution must be [width, height]");
    }
    c.width = res[0];
    c.height = res[1];

    if (n["T_cam_imu"]) {
      c.T_cam_imu = detail::toIsometry(detail::yamlToMatrix4d(n["T_cam_imu"]));
    } else if (i > 0 && n["T_cn_cnm1"]) {
      const auto & prev = cams.at("cam" + std::to_string(i - 1));
      c.T_cam_imu = detail::toIsometry(detail::yamlToMatrix4d(n["T_cn_cnm1"])) * prev.T_cam_imu;
    }
    cams[name] = c;
  }
  if (cams.empty()) {
    throw std::runtime_error("no camN entries found in '" + path + "'");
  }
  return cams;
}

// Virtual rectified pinhole pair built from two (fisheye) cameras.
// Rectified frame axes follow script/3_get_undistort_kalibr_info.py:
//   x: baseline from first to second camera,
//   y: first camera optical axis x baseline,
//   z: x * y (first optical axis made orthogonal to the baseline).
struct StereoRectification
{
  Eigen::Matrix3d R_first_rect;   // rotates rectified-frame vectors into the first camera frame
  Eigen::Matrix3d R_second_rect;  // rotates rectified-frame vectors into the second camera frame
  double baseline = 0.0;          // metres
  Eigen::Isometry3d T_imu_first_rect;   // pose of the rectified first frame in the IMU frame
  Eigen::Isometry3d T_imu_second_rect;  // pose of the rectified second frame in the IMU frame
};

inline StereoRectification computeStereoRectification(
  const KalibrCamera & first, const KalibrCamera & second)
{
  const Eigen::Isometry3d T_second_first = second.T_cam_imu * first.T_cam_imu.inverse();
  const Eigen::Vector3d x = T_second_first.inverse().translation();  // second centre in first frame
  if (x.norm() < 1e-6) {
    throw std::runtime_error("stereo cameras " + first.name + " and " + second.name +
            " have the same optical centre");
  }
  const Eigen::Vector3d y = Eigen::Vector3d::UnitZ().cross(x);
  const Eigen::Vector3d z = x.cross(y);

  StereoRectification r;
  r.baseline = x.norm();
  r.R_first_rect.col(0) = x.normalized();
  r.R_first_rect.col(1) = y.normalized();
  r.R_first_rect.col(2) = z.normalized();
  r.R_second_rect = T_second_first.linear() * r.R_first_rect;

  const Eigen::Isometry3d T_imu_first = first.T_imu_cam();
  r.T_imu_first_rect = Eigen::Isometry3d::Identity();
  r.T_imu_first_rect.linear() = T_imu_first.linear() * r.R_first_rect;
  r.T_imu_first_rect.translation() = T_imu_first.translation();
  r.T_imu_second_rect = r.T_imu_first_rect;
  r.T_imu_second_rect.translation() = second.T_imu_cam().translation();
  return r;
}

}  // namespace seeker
