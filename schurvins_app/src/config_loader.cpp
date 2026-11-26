#include "schurvins_app/config_loader.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace schurvins_app {
namespace {

template <typename T>
T get_opt(const YAML::Node& root, const char* key, const T& default_val) {
  const YAML::Node node = root[key];
  if (!node || node.IsNull()) {
    return default_val;
  }
  return node.as<T>();
}

}  // namespace

RuntimeConfig RuntimeConfig::load(const std::string& yaml_path) {
  if (yaml_path.empty()) {
    throw std::runtime_error("parameter --config is required");
  }
  const YAML::Node root = YAML::LoadFile(yaml_path);
  if (!root || !root.IsMap()) {
    throw std::runtime_error("config file must be a YAML map: " + yaml_path);
  }

  RuntimeConfig cfg;

  // System & IO options
  cfg.half_resolution = get_opt<bool>(root, "half_resolution", true);
  cfg.apply_imu_bias = get_opt<bool>(root, "apply_imu_bias", true);
  if (root["imu_time_offset_sec"] && !root["imu_time_offset_sec"].IsNull()) {
    cfg.has_imu_time_offset_override = true;
    cfg.imu_time_offset_sec = root["imu_time_offset_sec"].as<double>();
    if (!std::isfinite(cfg.imu_time_offset_sec) || std::abs(cfg.imu_time_offset_sec) > 10.0) {
      throw std::runtime_error("invalid imu_time_offset_sec in config");
    }
  }
  cfg.set_initial_attitude_from_gravity =
      get_opt<bool>(root, "set_initial_attitude_from_gravity", true);
  cfg.automatic_reinitialization =
      get_opt<bool>(root, "automatic_reinitialization", true);
  const int reserve_mb = get_opt<int>(root, "memory_reserve_mb", 512);
  if (reserve_mb < 0) {
    throw std::runtime_error("memory_reserve_mb must be non-negative");
  }
  cfg.memory_reserve_mb = static_cast<uint64_t>(reserve_mb);

  // Initial pose
  const double qw = get_opt<double>(root, "T_world_imuinit/qw", 1.0);
  const double qx = get_opt<double>(root, "T_world_imuinit/qx", 0.0);
  const double qy = get_opt<double>(root, "T_world_imuinit/qy", 0.0);
  const double qz = get_opt<double>(root, "T_world_imuinit/qz", 0.0);
  const double tx = get_opt<double>(root, "T_world_imuinit/tx", 0.0);
  const double ty = get_opt<double>(root, "T_world_imuinit/ty", 0.0);
  const double tz = get_opt<double>(root, "T_world_imuinit/tz", 0.0);
  Eigen::Quaterniond rotation(qw, qx, qy, qz);
  const svo::Vector3d position(tx, ty, tz);
  const double rotation_norm = rotation.norm();
  if (!std::isfinite(rotation_norm) || rotation_norm == 0.0 || !position.allFinite()) {
    throw std::runtime_error("T_world_imuinit requires a finite position and a nonzero finite quaternion");
  }
  rotation.coeffs() /= rotation_norm;
  cfg.T_world_imuinit = svo::Transformation(svo::Quaternion(rotation), position);

  // BaseOptions
  auto& b = cfg.base_options;
  b.schurvins_initialize_from_frame_pose = true;
  b.max_n_kfs = static_cast<size_t>(get_opt<int>(root, "max_n_kfs", 10));
  b.use_imu = get_opt<bool>(root, "use_imu", true);
  b.trace_statistics = get_opt<bool>(root, "trace_statistics", false);
  b.trace_dir = get_opt<std::string>(root, "trace_dir", "/tmp");
  b.quality_min_fts = static_cast<size_t>(get_opt<int>(root, "quality_min_fts", 40));
  b.quality_max_fts_drop = get_opt<int>(root, "quality_max_drop_fts", 40);
  b.relocalization_max_trials =
      static_cast<size_t>(get_opt<int>(root, "relocalization_max_trials", 5));
  b.poseoptim_prior_lambda = get_opt<double>(root, "poseoptim_prior_lambda", 0.0);
  b.poseoptim_using_unit_sphere = get_opt<bool>(root, "poseoptim_using_unit_sphere", true);
  b.img_align_prior_lambda_rot = get_opt<double>(root, "img_align_prior_lambda_rot", 0.5);
  b.img_align_prior_lambda_trans = get_opt<double>(root, "img_align_prior_lambda_trans", 0.0);
  b.structure_optimization_max_pts = get_opt<int>(root, "structure_optimization_max_pts", 20);
  b.init_map_scale = get_opt<double>(root, "map_scale", 1.5);
  const std::string kf_crit = get_opt<std::string>(root, "kfselect_criterion", "FORWARD");
  b.kfselect_criterion = (kf_crit == "FORWARD") ? svo::KeyframeCriterion::FORWARD
                                                : svo::KeyframeCriterion::DOWNLOOKING;
  b.kfselect_min_dist = get_opt<double>(root, "kfselect_min_dist", 0.12);
  b.kfselect_numkfs_upper_thresh =
      static_cast<size_t>(get_opt<int>(root, "kfselect_numkfs_upper_thresh", 140));
  b.kfselect_numkfs_lower_thresh =
      static_cast<size_t>(get_opt<int>(root, "kfselect_numkfs_lower_thresh", 100));
  b.kfselect_min_dist_metric = get_opt<double>(root, "kfselect_min_dist_metric", 0.1);
  b.kfselect_min_angle = get_opt<double>(root, "kfselect_min_angle", 20.0);
  b.kfselect_min_disparity = get_opt<double>(root, "kfselect_min_disparity", 40.0);
  b.kfselect_min_num_frames_between_kfs =
      get_opt<int>(root, "kfselect_min_num_frames_between_kfs", 2);
  b.kfselect_backend_max_time_sec =
      get_opt<double>(root, "kfselect_backend_max_time_sec", 3.0);
  const int img_align_max_level = get_opt<int>(root, "img_align_max_level", 4);
  const int img_align_min_level = get_opt<int>(root, "img_align_min_level", 2);
  if (img_align_min_level < 0 || img_align_min_level > img_align_max_level ||
      img_align_max_level >= std::numeric_limits<int>::digits) {
    throw std::runtime_error("require 0 <= img_align_min_level <= img_align_max_level < " +
                             std::to_string(std::numeric_limits<int>::digits));
  }
  b.img_align_max_level = img_align_max_level;
  b.img_align_min_level = img_align_min_level;
  b.img_align_robustification = get_opt<bool>(root, "img_align_robustification", false);
  b.img_align_use_distortion_jacobian =
      get_opt<bool>(root, "img_align_use_distortion_jacobian", true);
  b.img_align_est_illumination_gain =
      get_opt<bool>(root, "img_align_est_illumination_gain", true);
  b.img_align_est_illumination_offset =
      get_opt<bool>(root, "img_align_est_illumination_offset", true);
  b.poseoptim_thresh = get_opt<double>(root, "poseoptim_thresh", 2.0);
  b.update_seeds_with_old_keyframes =
      get_opt<bool>(root, "update_seeds_with_old_keyframes", true);
  b.use_async_reprojectors = get_opt<bool>(root, "use_async_reprojectors", false);
  b.backend_scale_stable_thresh = get_opt<double>(root, "backend_scale_stable_thresh", 0.02);
  b.global_map_lc_timeout_sec_ = get_opt<double>(root, "global_map_timeout_sec", 2.0);
  b.window_size_ = get_opt<int>(root, "window_size", 4);
  b.obs_dev_ = get_opt<double>(root, "obs_dev", 2.0);

  // DetectorOptions
  auto& det = cfg.detector_options;
  const int grid_size = get_opt<int>(root, "grid_size", 25);
  const int n_pyr_levels = get_opt<int>(root, "n_pyr_levels", 3);
  if (n_pyr_levels < 1 || n_pyr_levels > img_align_max_level + 1) {
    throw std::runtime_error("require 1 <= n_pyr_levels <= img_align_max_level + 1");
  }
  det.cell_size = grid_size;
  det.max_level = n_pyr_levels - 1;
  det.threshold_primary = get_opt<int>(root, "detector_threshold_primary", 10);
  det.threshold_secondary = get_opt<int>(root, "detector_threshold_secondary", 200);
  det.threshold_shitomasi = get_opt<int>(root, "detector_threshold_shitomasi", 50);
  det.detector_type = get_opt<bool>(root, "use_edgelets", false)
                          ? svo::DetectorType::kFastGrad
                          : svo::DetectorType::kFast;
  if (det.detector_type == svo::DetectorType::kFastGrad && img_align_max_level == 0) {
    throw std::runtime_error("use_edgelets requires img_align_max_level >= 1");
  }

  // DepthFilterOptions
  auto& df = cfg.depth_filter_options;
  const int max_fts = get_opt<int>(root, "max_fts", 180);
  const int max_map_fts = get_opt<int>(root, "max_map_fts", 300);
  df.max_search_level = static_cast<size_t>(n_pyr_levels - 1);
  df.use_threaded_depthfilter = get_opt<bool>(root, "use_threaded_depthfilter", true);
  df.seed_convergence_sigma2_thresh =
      get_opt<double>(root, "seed_convergence_sigma2_thresh", 200.0);
  df.mappoint_convergence_sigma2_thresh =
      get_opt<double>(root, "mappoint_convergence_sigma2_thresh", 500.0);
  df.scan_epi_unit_sphere = get_opt<bool>(root, "scan_epi_unit_sphere", true);
  df.affine_est_offset = get_opt<bool>(root, "depth_filter_affine_est_offset", true);
  df.affine_est_gain = get_opt<bool>(root, "depth_filter_affine_est_gain", false);
  df.max_n_seeds_per_frame =
      static_cast<size_t>(static_cast<double>(max_fts) * get_opt<double>(root, "max_seeds_ratio", 3.0));
  df.max_map_seeds_per_frame = static_cast<size_t>(max_map_fts);
  df.extra_map_points = get_opt<bool>(root, "depth_filter_extra_map_points", false);

  // InitializationOptions (stereo always uses kStereo)
  auto& init = cfg.init_options;
  init.init_min_features = static_cast<size_t>(get_opt<int>(root, "init_min_features", 60));
  init.init_min_tracked = static_cast<size_t>(get_opt<int>(root, "init_min_tracked", 80));
  init.init_min_inliers = static_cast<size_t>(get_opt<int>(root, "init_min_inliers", 70));
  init.init_min_disparity = get_opt<double>(root, "init_min_disparity", 30.0);
  init.init_min_features_factor = get_opt<double>(root, "init_min_features_factor", 2.0);
  init.reproj_error_thresh = get_opt<double>(root, "reproj_err_thresh", 2.0);
  init.init_disparity_pivot_ratio = get_opt<double>(root, "init_disparity_pivot_ratio", 0.5);
  init.init_type = svo::InitializerType::kStereo;

  // StereoTriangulationOptions
  auto& st = cfg.stereo_options;
  st.triangulate_n_features = static_cast<size_t>(max_fts);
  st.max_depth_inv = get_opt<double>(root, "max_depth_inv", 0.05);
  st.min_depth_inv = get_opt<double>(root, "min_depth_inv", 1.0);
  st.mean_depth_inv = get_opt<double>(root, "mean_depth_inv", 0.3);

  // ReprojectorOptions
  auto& rep = cfg.reprojector_options;
  rep.max_n_kfs = static_cast<size_t>(get_opt<int>(root, "reprojector_max_n_kfs", 5));
  rep.max_n_features_per_frame = static_cast<size_t>(max_fts);
  rep.cell_size = static_cast<size_t>(grid_size);
  rep.reproject_unconverged_seeds = get_opt<bool>(root, "reproject_unconverged_seeds", true);
  rep.max_unconverged_seeds_ratio = get_opt<double>(root, "max_unconverged_seeds_ratio", 0.2);
  rep.min_required_features = b.quality_min_fts;
  rep.seed_sigma2_thresh = df.seed_convergence_sigma2_thresh;
  rep.affine_est_offset = get_opt<bool>(root, "reprojector_affine_est_offset", true);
  rep.affine_est_gain = get_opt<bool>(root, "reprojector_affine_est_gain", false);
  rep.max_fixed_landmarks =
      static_cast<size_t>(get_opt<int>(root, "reprojector_max_fixed_landmarks", 50));
  rep.max_n_global_kfs =
      static_cast<size_t>(get_opt<int>(root, "reprojector_max_n_global_kfs", 20));
  rep.use_kfs_from_global_map =
      get_opt<bool>(root, "reprojector_use_kfs_from_global_map", false);
  rep.fixed_lm_grid_size =
      static_cast<size_t>(get_opt<int>(root, "reprojector_fixed_lm_grid_size", 50));

  // FeatureTrackerOptions
  cfg.tracker_options.klt_max_level = get_opt<int>(root, "klt_max_level", 4);
  cfg.tracker_options.klt_min_level = get_opt<int>(root, "klt_min_level", 0);

  // IMUHandlerOptions
  cfg.imu_handler_options.temporal_stationary_check =
      get_opt<bool>(root, "imu_temporal_stationary_check", false);
  cfg.imu_handler_options.temporal_window_length_sec_ =
      get_opt<double>(root, "imu_temporal_window_length_sec", 0.5);
  cfg.imu_handler_options.stationary_acc_sigma_thresh_ =
      get_opt<double>(root, "stationary_acc_sigma_thresh", 0.0);
  cfg.imu_handler_options.stationary_gyr_sigma_thresh_ =
      get_opt<double>(root, "stationary_gyr_sigma_thresh", 0.0);

  return cfg;
}

}  // namespace schurvins_app
