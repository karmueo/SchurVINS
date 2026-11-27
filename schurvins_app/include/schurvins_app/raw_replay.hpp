#pragma once

#include <string>

namespace schurvins_app {

enum class ConfigSource { kFile, kDirectory };

struct RunnerArgs {
  std::string in_raw;
  std::string calibration;
  std::string config;
  std::string outdir;
};

struct ReplayFps {
  double vio_average_fps;
  double e2e_average_fps;
};

bool parse_runner_args(int argc, char** argv, ConfigSource source, RunnerArgs& args);
void init_replay_logging(const char* program);

/// An explicit trajectory path selects batch replay with stdout and stderr redirected to a log.
ReplayFps replay_raw(const RunnerArgs& args, const std::string& trajectory_path = {});

}  // namespace schurvins_app
