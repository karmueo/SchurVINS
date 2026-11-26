#pragma once

#include <string>

#include <svo/direct/depth_filter.h>
#include <svo/direct/feature_detection_types.h>
#include <svo/frame_handler_base.h>
#include <svo/imu_handler.h>
#include <svo/initialization.h>
#include <svo/reprojector.h>
#include <svo/stereo_triangulation.h>
#include <svo/tracker/feature_tracking_types.h>

namespace schurvins_app {

struct RuntimeConfig {
  // System & IO options
  bool half_resolution = true;
  bool apply_imu_bias = true;
  bool has_imu_time_offset_override = false;
  double imu_time_offset_sec = 0.0;
  bool set_initial_attitude_from_gravity = true;
  bool automatic_reinitialization = true;
  uint64_t memory_reserve_mb = 512;

  // Initial pose
  svo::Transformation T_world_imuinit;

  // SVO / SchurVINS options
  svo::BaseOptions base_options;
  svo::DetectorOptions detector_options;
  svo::DepthFilterOptions depth_filter_options;
  svo::InitializationOptions init_options;
  svo::StereoTriangulationOptions stereo_options;
  svo::ReprojectorOptions reprojector_options;
  svo::FeatureTrackerOptions tracker_options;
  svo::IMUHandlerOptions imu_handler_options;

  static RuntimeConfig load(const std::string& yaml_path);
};

}  // namespace schurvins_app
