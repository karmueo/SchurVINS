#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace schurvins_app {

/// Resolves the output trajectory path following the naming rule:
///   - Default (empty outdir): <cwd>/output/<in_raw_name>_schurvins_<YYYYMMDD_HHMMSS>/<in_raw_name>_schurvins_<YYYYMMDD_HHMMSS>.txt
///   - Explicit outdir:        <outdir>/<in_raw_name>_schurvins_<YYYYMMDD_HHMMSS>.txt
std::string resolve_trajectory_output_path(const std::string& in_raw_dir,
                                           const std::string& outdir);

/// Publishes a TUM trajectory atomically, adding a numeric suffix on collision.
class TrajectoryWriter {
 public:
  explicit TrajectoryWriter(const std::string& output_path);
  ~TrajectoryWriter();

  TrajectoryWriter(const TrajectoryWriter&) = delete;
  TrajectoryWriter& operator=(const TrajectoryWriter&) = delete;

  void write(int64_t timestamp_ns, const Eigen::Vector3d& position,
             const Eigen::Quaterniond& orientation);
  void commit();

  /// Returns the requested path before commit and the published path afterward.
  const std::string& output_path() const { return output_; }
  std::size_t count() const { return count_; }

 private:
  void cleanup() noexcept;

  std::string output_;
  std::string temporary_;
  std::FILE* file_ = nullptr;
  bool committed_ = false;
  std::size_t count_ = 0;
};

}  // namespace schurvins_app
