#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <glog/logging.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <svo/common/conversions.h>
#include <svo/common/frame.h>
#include <svo/frame_handler_stereo.h>
#include <svo/imu_handler.h>
#include <svo/schur_vins.h>

#include "schurvins_app/calibration_loader.hpp"
#include "schurvins_app/config_loader.hpp"
#include "schurvins_app/raw_dataset.hpp"
#include "schurvins_app/trajectory_writer.hpp"

namespace {

constexpr int64_t kNanos = 1000000000LL;

struct CliArgs {
  std::string in_raw;
  std::string calibration;
  std::string config;
  std::string outdir;
};

void print_usage(const char* prog) {
  std::cout << "Usage:\n  " << prog
            << " --in_raw <raw_dir> --calibration <calib.yaml> --config <config.yaml>"
            << " [--outdir <output_dir>]\n\n"
            << "Options:\n"
            << "  --in_raw <dir>         Path to RAW dataset directory (contains images/ & aligned/)\n"
            << "  --calibration <file>   Path to camera & IMU calibration YAML\n"
            << "  --config <file>        Path to SchurVINS system & algorithm YAML\n"
            << "  --outdir <dir>         Optional output directory (default: ./output/<in_raw>_schurvins_<timestamp>)\n"
            << "  -h, --help             Show this help message\n";
}

bool parse_cli(int argc, char** argv, CliArgs& args) {
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "-h" || key == "--help") {
      print_usage(argv[0]);
      return false;
    }
    auto require_value = [&](const std::string& opt) -> std::string {
      if (i + 1 >= argc) {
        throw std::runtime_error("missing value for argument " + opt);
      }
      return argv[++i];
    };
    if (key == "--in_raw") {
      args.in_raw = require_value(key);
    } else if (key == "--calibration") {
      args.calibration = require_value(key);
    } else if (key == "--config") {
      args.config = require_value(key);
    } else if (key == "--outdir") {
      args.outdir = require_value(key);
    } else {
      throw std::runtime_error("unknown argument: " + key);
    }
  }
  if (args.in_raw.empty()) {
    throw std::runtime_error("argument --in_raw is required");
  }
  if (args.calibration.empty()) {
    throw std::runtime_error("argument --calibration is required");
  }
  if (args.config.empty()) {
    throw std::runtime_error("argument --config is required");
  }
  return true;
}

std::string expand_tilde(const std::string& path) {
  if (path.empty() || path.front() != '~') {
    return path;
  }
  if (path.size() == 1 || path[1] == '/') {
    const char* home = std::getenv("HOME");
    if (home) {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}

bool decode_stereo_pair(const std::vector<uint8_t>& encoded_bytes, int expected_cam_width,
                        int expected_cam_height, bool half_resolution, cv::Mat& left_gray,
                        cv::Mat& right_gray) {
  cv::Mat raw_buf(1, static_cast<int>(encoded_bytes.size()), CV_8UC1,
                  const_cast<uint8_t*>(encoded_bytes.data()));
  cv::Mat decoded = cv::imdecode(raw_buf, cv::IMREAD_GRAYSCALE);
  if (decoded.empty()) {
    return false;
  }
  if (decoded.cols != expected_cam_width * 2 || decoded.rows != expected_cam_height) {
    throw std::runtime_error("unexpected stereo image dimensions " +
                             std::to_string(decoded.cols) + "x" +
                             std::to_string(decoded.rows) + ", expected " +
                             std::to_string(expected_cam_width * 2) + "x" +
                             std::to_string(expected_cam_height));
  }

  cv::Mat left_full = decoded(cv::Rect(0, 0, expected_cam_width, expected_cam_height));
  cv::Mat right_full =
      decoded(cv::Rect(expected_cam_width, 0, expected_cam_width, expected_cam_height));

  if (half_resolution) {
    cv::resize(left_full, left_gray, cv::Size(expected_cam_width / 2, expected_cam_height / 2),
               0.0, 0.0, cv::INTER_AREA);
    cv::resize(right_full, right_gray, cv::Size(expected_cam_width / 2, expected_cam_height / 2),
               0.0, 0.0, cv::INTER_AREA);
  } else {
    left_gray = left_full.clone();
    right_gray = right_full.clone();
  }
  return true;
}

bool set_imu_prior(svo::FrameHandlerStereo& svo, svo::ImuHandler& imu_handler,
                   int64_t rel_timestamp_ns, bool set_initial_attitude_from_gravity) {
  const double timestamp_sec =
      static_cast<double>(rel_timestamp_ns) * svo::common::conversions::kNanoSecondsToSeconds;
  if (!svo.hasStarted() && set_initial_attitude_from_gravity) {
    svo::Quaternion R_imu_world;
    if (!imu_handler.getInitialAttitude(timestamp_sec, R_imu_world)) {
      return false;
    }
    svo.setRotationPrior(R_imu_world);
    return true;
  }
  if (const auto last_frames = svo.getLastFrames()) {
    const double last_timestamp_sec =
        static_cast<double>(last_frames->getMinTimestampNanoseconds()) *
        svo::common::conversions::kNanoSecondsToSeconds;
    svo::Quaternion R_lastimu_newimu;
    if (imu_handler.getRelativeRotationPrior(
            last_timestamp_sec, timestamp_sec, false, R_lastimu_newimu)) {
      svo.setRotationIncrementPrior(R_lastimu_newimu);
    }
  }
  return true;
}

double bytes_to_mib(uint64_t bytes) {
  return static_cast<double>(bytes) / (1024.0 * 1024.0);
}

void validate_replay_timing(const schurvins_app::RawDataset& dataset, int64_t imu_offset_ns) {
  const auto& images = dataset.images();
  const auto& imu = dataset.imu();
  if (imu_offset_ns > 0 && imu.back().time_ns > std::numeric_limits<int64_t>::max() - imu_offset_ns) {
    throw std::runtime_error("IMU time offset overflows the last IMU timestamp");
  }

  const auto image_is_after = [](int64_t timestamp, const schurvins_app::RawImageEntry& image) {
    return timestamp < image.cam_time_ns;
  };
  const auto first_image = std::upper_bound(
      images.begin(), images.end(), imu.front().time_ns + imu_offset_ns, image_is_after);
  const auto image_end = std::upper_bound(
      first_image, images.end(), imu.back().time_ns + imu_offset_ns, image_is_after);
  if (first_image == image_end) {
    throw std::runtime_error("no usable camera/IMU timestamp overlap after applying the IMU offset");
  }

  // Check intervals needed to propagate between images, including interpolation at the edges.
  constexpr int64_t max_imu_gap_ns = schur_vins::SchurVINS::kMaxPredictionDt * kNanos;
  const auto imu_is_after = [imu_offset_ns](int64_t timestamp, const schurvins_app::RawImuSample& sample) {
    return timestamp < sample.time_ns + imu_offset_ns;
  };
  auto next = std::upper_bound(imu.begin(), imu.end(), first_image->cam_time_ns, imu_is_after);
  const int64_t last_image_ns = (image_end - 1)->cam_time_ns;
  for (; next != imu.end(); ++next) {
    const int64_t before_ns = (next - 1)->time_ns + imu_offset_ns;
    if (before_ns >= last_image_ns) {
      break;
    }
    const int64_t after_ns = next->time_ns + imu_offset_ns;
    if (after_ns - before_ns >= max_imu_gap_ns) {
      throw std::runtime_error("IMU gap too large between corrected timestamps " +
                               std::to_string(before_ns) + " and " + std::to_string(after_ns) + " ns");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  FLAGS_minloglevel = google::WARNING;

  try {
    CliArgs args;
    if (!parse_cli(argc, argv, args)) {
      return 0;
    }
    args.in_raw = expand_tilde(args.in_raw);
    args.calibration = expand_tilde(args.calibration);
    args.config = expand_tilde(args.config);
    args.outdir = expand_tilde(args.outdir);

    const auto wall_total_start = std::chrono::steady_clock::now();

    // 1. Load calibration & configuration
    auto calib = schurvins_app::CalibrationData::load(args.calibration);
    auto cfg = schurvins_app::RuntimeConfig::load(args.config);
    const int raw_cam_w = calib.cameras[0].width;
    const int raw_cam_h = calib.cameras[0].height;
    const int effective_min_dimension = std::min(raw_cam_w, raw_cam_h) / (cfg.half_resolution ? 2 : 1);
    if ((effective_min_dimension >> cfg.base_options.img_align_max_level) == 0) {
      throw std::runtime_error("img_align_max_level is too high for the configured image dimensions");
    }
    const double imu_time_offset_sec = cfg.has_imu_time_offset_override
                                           ? cfg.imu_time_offset_sec
                                           : calib.imu_time_offset_sec;
    const int64_t imu_offset_ns = static_cast<int64_t>(std::llround(imu_time_offset_sec * kNanos));

    // 2. Load RAW dataset metadata and evaluate memory budget for preloading
    const auto io_load_start = std::chrono::steady_clock::now();
    schurvins_app::RawDataset dataset(args.in_raw, cfg.memory_reserve_mb);
    validate_replay_timing(dataset, imu_offset_ns);
    const auto io_load_end = std::chrono::steady_clock::now();
    const double preload_sec =
        std::chrono::duration<double>(io_load_end - io_load_start).count();

    const auto& mem = dataset.memory_report();
    std::cout << std::fixed << std::setprecision(2)
              << "[Memory] MemAvailable=" << bytes_to_mib(mem.mem_available_bytes) << " MiB, "
              << "Reserve=" << bytes_to_mib(mem.reserve_bytes) << " MiB, "
              << "DatasetImages=" << bytes_to_mib(mem.total_image_bytes) << " MiB, "
              << "EstimatedNeed=" << bytes_to_mib(mem.required_bytes) << " MiB -> "
              << (mem.preloaded_in_memory ? "PRELOAD_IN_MEMORY" : "STREAM_FROM_DISK")
              << " (load_time=" << preload_sec << "s)" << std::endl;
    std::cout << "[Dataset] Images=" << dataset.images().size()
              << ", IMU=" << dataset.imu().size()
              << ", HalfRes=" << (cfg.half_resolution ? "true" : "false")
              << ", ImuTimeOffsetSec=" << std::setprecision(6) << imu_time_offset_sec
              << ", ApplyImuBias=" << (cfg.apply_imu_bias ? "true" : "false") << std::endl;

    // 3. Build cameras, IMU handler, and SchurVINS stereo pipeline
    auto camera_bundle = calib.build_camera_bundle(cfg.half_resolution);
    auto imu_calib = calib.build_imu_calibration();
    auto imu_init = calib.build_imu_initialization(cfg.apply_imu_bias);
    auto imu_handler =
        std::make_shared<svo::ImuHandler>(imu_calib, imu_init, cfg.imu_handler_options);

    auto svo = std::make_shared<svo::FrameHandlerStereo>(
        cfg.base_options, cfg.depth_filter_options, cfg.detector_options, cfg.init_options,
        cfg.stereo_options, cfg.reprojector_options, cfg.tracker_options, camera_bundle);
    svo->setInitialImuPose(cfg.T_world_imuinit);
    svo->setImuHandler(imu_handler);
    svo->start();

    // 4. Prepare TUM trajectory writer
    const std::string traj_path =
        schurvins_app::resolve_trajectory_output_path(args.in_raw, args.outdir);
    schurvins_app::TrajectoryWriter writer(traj_path);

    // 5. Align time anchor to keep relative double timestamps near 0 for full precision
    const auto& imu_samples = dataset.imu();
    const auto& image_entries = dataset.images();
    const int64_t first_imu_ns = imu_samples.front().time_ns + imu_offset_ns;
    const int64_t last_imu_ns = imu_samples.back().time_ns + imu_offset_ns;
    const int64_t anchor_ns = std::min(first_imu_ns, image_entries.front().cam_time_ns);

    std::size_t imu_idx = 0;
    int64_t last_fed_imu_ns = std::numeric_limits<int64_t>::min();
    std::size_t fed_imu_count = 0;

    std::size_t skipped_early = 0;
    std::size_t skipped_late = 0;
    std::size_t failed_decode = 0;
    std::size_t processed_frames = 0;
    std::chrono::steady_clock::duration vio_compute_duration{0};

    auto feed_imu_sample = [&](const schurvins_app::RawImuSample& s) {
      const int64_t corrected_ns = s.time_ns + imu_offset_ns;
      const double rel_sec =
          static_cast<double>(corrected_ns - anchor_ns) * svo::common::conversions::kNanoSecondsToSeconds;
      const Eigen::Vector3d gyro = cfg.apply_imu_bias ? (s.gyro - calib.gyro_bias) : s.gyro;
      const Eigen::Vector3d accel = cfg.apply_imu_bias ? (s.accel - calib.accel_bias) : s.accel;
      imu_handler->addImuMeasurement(svo::ImuMeasurement(rel_sec, gyro, accel));
      last_fed_imu_ns = corrected_ns;
      ++fed_imu_count;
    };

    for (std::size_t img_idx = 0; img_idx < image_entries.size(); ++img_idx) {
      const auto& entry = image_entries[img_idx];
      const int64_t t_img_ns = entry.cam_time_ns;

      if (t_img_ns <= first_imu_ns) {
        ++skipped_early;
        continue;
      }
      if (t_img_ns > last_imu_ns) {
        ++skipped_late;
        continue;
      }

      // Decode and resize OUTSIDE VIO compute timer
      const auto encoded_bytes = dataset.get_image_bytes(img_idx);
      cv::Mat left_gray;
      cv::Mat right_gray;
      if (!decode_stereo_pair(encoded_bytes, raw_cam_w, raw_cam_h, cfg.half_resolution,
                              left_gray, right_gray)) {
        ++failed_decode;
        continue;
      }

      const int64_t rel_img_ns = t_img_ns - anchor_ns;

      // VIO compute timing window (excludes disk IO, JPEG decode, split, resize, and file write)
      const auto vio_t0 = std::chrono::steady_clock::now();

      while (imu_idx < imu_samples.size() &&
             (imu_samples[imu_idx].time_ns + imu_offset_ns) <= t_img_ns) {
        feed_imu_sample(imu_samples[imu_idx]);
        ++imu_idx;
      }
      // Feed one extra IMU measurement strictly after t_img_ns for ImuHandler edge interpolation.
      if (last_fed_imu_ns <= t_img_ns && imu_idx < imu_samples.size()) {
        feed_imu_sample(imu_samples[imu_idx]);
        ++imu_idx;
      }

      if (fed_imu_count < 2 || last_fed_imu_ns < t_img_ns ||
          !set_imu_prior(*svo, *imu_handler, rel_img_ns, cfg.set_initial_attitude_from_gravity)) {
        vio_compute_duration += std::chrono::steady_clock::now() - vio_t0;
        ++skipped_early;
        continue;
      }

      if (svo->stage() == svo::Stage::kPaused && cfg.automatic_reinitialization) {
        svo->start();
      }

      const bool accepted =
          svo->addImageBundle({left_gray, right_gray}, static_cast<uint64_t>(rel_img_ns));

      const auto vio_t1 = std::chrono::steady_clock::now();
      vio_compute_duration += (vio_t1 - vio_t0);

      if (!accepted) {
        continue;
      }
      ++processed_frames;
      if (svo->stage() != svo::Stage::kTracking) {
        continue;
      }
      const auto last_frames = svo->getLastFrames();
      if (last_frames && last_frames->getMinTimestampNanoseconds() == rel_img_ns) {
        const svo::Transformation T_W_B = last_frames->get_T_W_B();
        writer.write(t_img_ns, T_W_B.getPosition(), T_W_B.getEigenQuaternion());
      }
    }

    if (writer.count() == 0) {
      throw std::runtime_error("no trajectory poses were produced (processed frames: " +
                               std::to_string(processed_frames) + ", decode failures: " +
                               std::to_string(failed_decode) + ")");
    }
    writer.commit();
    const auto wall_total_end = std::chrono::steady_clock::now();
    std::cout << "[Output] TUM trajectory: " << writer.output_path() << std::endl;

    const double vio_sec = std::chrono::duration<double>(vio_compute_duration).count();
    const double wall_sec = std::chrono::duration<double>(wall_total_end - wall_total_start).count();
    const double vio_fps = (vio_sec > 0.0) ? (static_cast<double>(processed_frames) / vio_sec) : 0.0;
    const double e2e_fps = (wall_sec > 0.0) ? (static_cast<double>(processed_frames) / wall_sec) : 0.0;

    std::cout << std::fixed << std::setprecision(2)
              << "PERFORMANCE: "
              << "processed_frames=" << processed_frames << ", "
              << "trajectory_poses=" << writer.count() << ", "
              << "skipped_early=" << skipped_early << ", "
              << "skipped_late=" << skipped_late << ", "
              << "failed_decode=" << failed_decode << ", "
              << "vio_time_s=" << std::setprecision(4) << vio_sec << ", "
              << "wall_time_s=" << wall_sec << ", "
              << "vio_average_fps=" << std::setprecision(2) << vio_fps << ", "
              << "e2e_average_fps=" << e2e_fps << std::endl;

    return 0;
  } catch (const std::exception& e) {
    std::cerr << "schurvins_raw_runner error: " << e.what() << std::endl;
    return 1;
  }
}
