#include "schurvins_app/calibration_loader.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <vikit/cameras/camera_geometry.h>
#include <vikit/cameras/equidistant_distortion.h>
#include <vikit/cameras/ncamera.h>
#include <vikit/cameras/pinhole_projection.h>
#include <yaml-cpp/yaml.h>

namespace schurvins_app {
namespace {

template <int N>
Eigen::Matrix<double, N, 1> parse_vector(const YAML::Node& node, const std::string& name) {
  if (!node || !node.IsSequence() || node.size() != N) {
    throw std::runtime_error(name + " must have " + std::to_string(N) + " values");
  }
  Eigen::Matrix<double, N, 1> result;
  for (int i = 0; i < N; ++i) {
    result(i) = node[i].as<double>();
  }
  if (!result.allFinite()) {
    throw std::runtime_error(name + " contains non-finite values");
  }
  return result;
}

double parse_positive(const YAML::Node& node, const char* name) {
  if (!node[name]) {
    throw std::runtime_error(std::string("missing calibration field: ") + name);
  }
  const double v = node[name].as<double>();
  if (!std::isfinite(v) || v <= 0.0) {
    throw std::runtime_error(std::string("invalid positive calibration field: ") + name);
  }
  return v;
}

}  // namespace

CalibrationData CalibrationData::load(const std::string& path) {
  if (path.empty()) {
    throw std::runtime_error("parameter --calibration is required");
  }
  const YAML::Node root = YAML::LoadFile(path);
  CalibrationData calib;

  for (int i = 0; i < 2; ++i) {
    const std::string name = "cam" + std::to_string(i);
    const YAML::Node cam_node = root[name];
    if (!cam_node) {
      throw std::runtime_error("missing camera section in calibration: " + name);
    }
    if (!cam_node["distortion_model"] ||
        cam_node["distortion_model"].as<std::string>() != "fisheye") {
      throw std::runtime_error(name + ": only fisheye distortion_model is supported");
    }

    auto& cam = calib.cameras[i];
    cam.intrinsics = parse_vector<4>(cam_node["intrinsics"], name + ".intrinsics");
    if (cam.intrinsics(0) <= 0.0 || cam.intrinsics(1) <= 0.0) {
      throw std::runtime_error(name + ": invalid focal length");
    }
    cam.distortion = parse_vector<4>(cam_node["distortion_coeffs"], name + ".distortion_coeffs");

    const Eigen::Vector2d res = parse_vector<2>(cam_node["resolution"], name + ".resolution");
    cam.width = static_cast<int>(res(0));
    cam.height = static_cast<int>(res(1));
    if (cam.width <= 0 || cam.height <= 0 || res(0) != cam.width || res(1) != cam.height ||
        (cam.width % 2) != 0 || (cam.height % 2) != 0) {
      throw std::runtime_error(name + ": resolution must contain positive even integers");
    }

    const YAML::Node T_node = cam_node["T_cam_imu"];
    if (!T_node || !T_node.IsSequence() || T_node.size() != 4) {
      throw std::runtime_error(name + ": invalid T_cam_imu");
    }
    for (int r = 0; r < 4; ++r) {
      cam.T_cam_imu.row(r) = parse_vector<4>(T_node[r], name + ".T_cam_imu").transpose();
    }
    // calib.yaml stores translation in millimeters; convert to meters.
    cam.T_cam_imu.block<3, 1>(0, 3) *= 0.001;

    const Eigen::Matrix3d R = cam.T_cam_imu.block<3, 3>(0, 0);
    if ((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
        std::abs(R.determinant() - 1.0) > 1e-5 ||
        (cam.T_cam_imu.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-10) {
      throw std::runtime_error(name + ": T_cam_imu is not a valid rigid transform");
    }
  }

  if (calib.cameras[0].width != calib.cameras[1].width ||
      calib.cameras[0].height != calib.cameras[1].height) {
    throw std::runtime_error("cam0 and cam1 must have identical resolution");
  }

  const YAML::Node imu_node = root["imu"];
  if (!imu_node) {
    throw std::runtime_error("missing imu section in calibration");
  }
  calib.accel_bias = parse_vector<3>(imu_node["accelerometer_bias"], "imu.accelerometer_bias");
  calib.gyro_bias =
      parse_vector<3>(imu_node["gyroscope_bias"], "imu.gyroscope_bias") * (M_PI / 180.0);

  if (root["update_rate"] && !root["update_rate"].IsNull()) {
    calib.update_rate = parse_positive(root, "update_rate");
  }
  calib.accel_noise_density = parse_positive(root, "accelerometer_noise_density");
  calib.accel_random_walk = parse_positive(root, "accelerometer_random_walk");
  calib.gyro_noise_density = parse_positive(root, "gyroscope_noise_density");
  calib.gyro_random_walk = parse_positive(root, "gyroscope_random_walk");

  const YAML::Node imu_offset = root["ROS.ImuTimeOffsetSec"];
  if (imu_offset && !imu_offset.IsNull()) {
    calib.imu_time_offset_sec = imu_offset.as<double>();
    if (!std::isfinite(calib.imu_time_offset_sec) || std::abs(calib.imu_time_offset_sec) > 10.0) {
      throw std::runtime_error("invalid ROS.ImuTimeOffsetSec");
    }
  }

  return calib;
}

svo::CameraBundlePtr CalibrationData::build_camera_bundle(bool half_resolution) const {
  using EquidistantGeom =
      vk::cameras::CameraGeometry<vk::cameras::PinholeProjection<vk::cameras::EquidistantDistortion>>;
  using EquidistantProj = vk::cameras::PinholeProjection<vk::cameras::EquidistantDistortion>;

  const double scale = half_resolution ? 0.5 : 1.0;
  std::vector<vk::cameras::Camera::Ptr> cam_vec;
  vk::cameras::TransformationVector T_C_B_vec;
  cam_vec.reserve(2);
  T_C_B_vec.reserve(2);

  for (int i = 0; i < 2; ++i) {
    const auto& src = cameras[i];
    const int width = half_resolution ? (src.width / 2) : src.width;
    const int height = half_resolution ? (src.height / 2) : src.height;
    const double fx = src.intrinsics(0) * scale;
    const double fy = src.intrinsics(1) * scale;
    const double cx = src.intrinsics(2) * scale;
    const double cy = src.intrinsics(3) * scale;

    vk::cameras::EquidistantDistortion dist(src.distortion(0), src.distortion(1),
                                            src.distortion(2), src.distortion(3));
    auto cam = std::make_shared<EquidistantGeom>(width, height,
                                                 EquidistantProj(fx, fy, cx, cy, dist));
    cam->setLabel("cam" + std::to_string(i));
    cam_vec.push_back(cam);

    // Orthonormalize R slightly before constructing kindr::QuatTransformation
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(src.T_cam_imu.block<3, 3>(0, 0),
                                          Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R_ortho = svd.matrixU() * svd.matrixV().transpose();
    if (R_ortho.determinant() < 0.0) {
      R_ortho.col(2) *= -1.0;
    }
    const Eigen::Vector3d t = src.T_cam_imu.block<3, 1>(0, 3);
    vk::cameras::Transformation T_cam_imu(
        vk::cameras::Quaternion(Eigen::Quaterniond(R_ortho)), t);
    T_C_B_vec.push_back(T_cam_imu);
  }

  return std::make_shared<vk::cameras::NCamera>(T_C_B_vec, cam_vec, "stereo_fisheye_rig");
}

svo::ImuCalibration CalibrationData::build_imu_calibration() const {
  svo::ImuCalibration imu_calib;
  imu_calib.delay_imu_cam = 0.0;
  imu_calib.max_imu_delta_t = 0.05;
  imu_calib.gyro_noise_density = gyro_noise_density;
  imu_calib.acc_noise_density = accel_noise_density;
  imu_calib.gyro_bias_random_walk_sigma = gyro_random_walk;
  imu_calib.acc_bias_random_walk_sigma = accel_random_walk;
  imu_calib.imu_rate = update_rate;
  return imu_calib;
}

svo::ImuInitialization CalibrationData::build_imu_initialization(bool apply_imu_bias) const {
  svo::ImuInitialization init;
  if (apply_imu_bias) {
    init.acc_bias.setZero();
    init.omega_bias.setZero();
  } else {
    init.acc_bias = accel_bias;
    init.omega_bias = gyro_bias;
  }
  return init;
}

}  // namespace schurvins_app
