#pragma once

#include <array>
#include <string>

#include <Eigen/Core>
#include <svo/common/camera.h>
#include <svo/common/imu_calibration.h>

namespace schurvins_app {

struct CameraCalibData {
  int width = 0;
  int height = 0;
  Eigen::Vector4d intrinsics = Eigen::Vector4d::Zero();   // fx, fy, cx, cy
  Eigen::Vector4d distortion = Eigen::Vector4d::Zero();   // k1, k2, k3, k4
  Eigen::Matrix4d T_cam_imu = Eigen::Matrix4d::Identity();
};

struct CalibrationData {
  std::array<CameraCalibData, 2> cameras;
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();   // m/s^2
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();    // rad/s
  double update_rate = 200.0;
  double accel_noise_density = 0.0;
  double accel_random_walk = 0.0;
  double gyro_noise_density = 0.0;
  double gyro_random_walk = 0.0;
  double imu_time_offset_sec = 0.0;

  static CalibrationData load(const std::string& path);

  /// Builds vikit NCamera bundle with PinholeProjection<EquidistantDistortion>.
  svo::CameraBundlePtr build_camera_bundle(bool half_resolution) const;

  /// Builds SVO ImuCalibration (delay_imu_cam is 0 because offset is applied directly to IMU stamps).
  svo::ImuCalibration build_imu_calibration() const;

  /// Builds SVO ImuInitialization (zero residual biases if pre-subtracted).
  svo::ImuInitialization build_imu_initialization(bool apply_imu_bias) const;
};

}  // namespace schurvins_app
