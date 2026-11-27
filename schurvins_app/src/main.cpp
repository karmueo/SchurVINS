#include "schurvins_app/raw_replay.hpp"

#include <exception>
#include <iostream>

int main(int argc, char** argv) {
  schurvins_app::init_replay_logging(argv[0]);
  try {
    schurvins_app::RunnerArgs args;
    if (!schurvins_app::parse_runner_args(argc, argv, schurvins_app::ConfigSource::kFile, args)) {
      return 0;
    }
    schurvins_app::replay_raw(args);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "schurvins_raw_runner error: " << e.what() << std::endl;
    return 1;
  }
}
