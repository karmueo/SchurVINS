#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace schurvins_app {

struct RawImageEntry {
  int64_t cam_time_ns = -1;
  std::string image_file;
  std::string image_path;
  uint64_t file_size_bytes = 0;
};

struct RawImuSample {
  int64_t time_ns = -1;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
};

struct MemoryBudgetReport {
  uint64_t total_image_bytes = 0;
  uint64_t metadata_bytes = 0;
  uint64_t required_bytes = 0;
  uint64_t mem_available_bytes = 0;
  uint64_t reserve_bytes = 0;
  bool preloaded_in_memory = false;
};

/// Loads RAW dataset metadata (image_timestamps.txt & imu.csv) and decides
/// whether compressed images fit safely in MemAvailable for in-memory preload.
class RawDataset {
 public:
  RawDataset(const std::string& directory, uint64_t reserve_mb);

  const std::string& directory() const { return directory_; }
  const std::string& image_timestamps_path() const { return image_timestamps_path_; }
  const std::string& imu_csv_path() const { return imu_csv_path_; }
  const std::vector<RawImageEntry>& images() const { return images_; }
  const std::vector<RawImuSample>& imu() const { return imu_; }
  const MemoryBudgetReport& memory_report() const { return memory_report_; }

  /// Returns raw compressed image bytes either from RAM cache or by reading from disk.
  std::vector<uint8_t> get_image_bytes(std::size_t index) const;

 private:
  std::string directory_;
  std::string images_directory_;
  std::string image_timestamps_path_;
  std::string imu_csv_path_;
  std::vector<RawImageEntry> images_;
  std::vector<RawImuSample> imu_;
  std::vector<std::vector<uint8_t>> cached_images_;
  MemoryBudgetReport memory_report_;
};

}  // namespace schurvins_app
