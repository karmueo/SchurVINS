#include "schurvins_app/raw_replay.hpp"
#include "schurvins_app/trajectory_writer.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

namespace fs = std::filesystem;
using schurvins_app::RunnerArgs;

constexpr char kWorkerMode[] = "--internal-replay";
volatile std::sig_atomic_t batch_signal = 0;
volatile std::sig_atomic_t active_worker = 0;

void forward_cancellation(pid_t worker, int signal) noexcept {
  ::kill(worker, signal);
  ::kill(worker, SIGCONT);  // Let a stopped worker receive the cancellation signal.
}

void cancel_batch(int signal) noexcept {
  const int saved_errno = errno;
  if (batch_signal == 0) {
    batch_signal = signal;
  }
  const pid_t worker = active_worker;
  if (worker > 0) {
    forward_cancellation(worker, batch_signal);
  }
  errno = saved_errno;
}

void install_batch_signal_handlers() {
  struct sigaction action {};
  ::sigemptyset(&action.sa_mask);
  ::sigaddset(&action.sa_mask, SIGINT);
  ::sigaddset(&action.sa_mask, SIGTERM);
  action.sa_handler = cancel_batch;
  if (::sigaction(SIGINT, &action, nullptr) != 0 || ::sigaction(SIGTERM, &action, nullptr) != 0) {
    throw std::system_error(errno, std::generic_category(), "install batch cancellation handlers");
  }

  action.sa_handler = SIG_DFL;
  if (::sigaction(SIGCHLD, &action, nullptr) != 0) {
    throw std::system_error(errno, std::generic_category(), "enable replay worker reaping");
  }

  action.sa_handler = SIG_IGN;
  if (::sigaction(SIGPIPE, &action, nullptr) != 0) {
    throw std::system_error(errno, std::generic_category(), "handle closed batch output pipe");
  }
  if (::sigprocmask(SIG_UNBLOCK, &action.sa_mask, nullptr) != 0) {
    throw std::system_error(errno, std::generic_category(), "unblock batch cancellation signals");
  }
}

class FileDescriptor {
 public:
  explicit FileDescriptor(int fd) : fd_(fd) {}
  ~FileDescriptor() {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  FileDescriptor(const FileDescriptor&) = delete;
  FileDescriptor& operator=(const FileDescriptor&) = delete;

  int get() const { return fd_; }

 private:
  int fd_;
};

struct RunOutputs {
  fs::path trajectory;
  fs::path log;
  FileDescriptor log_fd;
};

std::vector<fs::path> find_configs(const fs::path& config_dir) {
  if (!fs::is_directory(config_dir)) {
    throw std::runtime_error("config directory is not a directory: " + config_dir.string());
  }

  std::vector<fs::path> configs;
  for (const auto& entry : fs::directory_iterator(config_dir)) {
    auto extension = entry.path().extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    if ((extension == ".yaml" || extension == ".yml") && entry.is_regular_file()) {
      configs.push_back(entry.path());
    }
  }
  if (configs.empty()) {
    throw std::runtime_error("no .yaml or .yml config files in " + config_dir.string());
  }
  std::sort(configs.begin(), configs.end());
  return configs;
}

RunOutputs reserve_outputs(const fs::path& tum_dir, const fs::path& log_dir,
                           const std::string& base_name) {
  for (std::size_t suffix = 0; ; ++suffix) {
    const std::string stem = suffix == 0 ? base_name : base_name + "_" + std::to_string(suffix);
    fs::path trajectory = tum_dir / (stem + ".txt");
    if (fs::exists(fs::symlink_status(trajectory))) {
      continue;
    }

    // The exclusive log creation reserves this stem for both outputs.
    fs::path log = log_dir / (stem + ".log");
    int log_fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0666);
    if (log_fd < 0) {
      const int error = errno;
      if (error == EEXIST) {
        continue;
      }
      throw std::system_error(error, std::generic_category(), "create log file " + log.string());
    }
    if (log_fd <= STDERR_FILENO) {
      const int duplicate = ::fcntl(log_fd, F_DUPFD_CLOEXEC, STDERR_FILENO + 1);
      const int error = errno;
      ::close(log_fd);
      if (duplicate < 0) {
        throw std::system_error(error, std::generic_category(), "duplicate log file descriptor");
      }
      log_fd = duplicate;
    }
    return {std::move(trajectory), std::move(log), FileDescriptor(log_fd)};
  }
}

int wait_for_worker(pid_t child) {
  active_worker = child;
  if (batch_signal != 0) {
    forward_cancellation(child, batch_signal);
  }

  // Keep the PID reserved until the cancellation handler can no longer signal it.
  siginfo_t info{};
  int result;
  do {
    result = ::waitid(P_PID, child, &info, WEXITED | WNOWAIT);
  } while (result < 0 && errno == EINTR);
  active_worker = 0;
  if (result < 0) {
    throw std::system_error(errno, std::generic_category(), "wait for replay worker");
  }

  int status = 0;
  do {
    result = ::waitpid(child, &status, 0);
  } while (result < 0 && errno == EINTR);
  if (result < 0) {
    throw std::system_error(errno, std::generic_category(), "reap replay worker");
  }
  return status;
}

void replay_in_child(const char* program, const RunnerArgs& args, const fs::path& config,
                     const RunOutputs& outputs, int console_fd) {
  std::array<std::string, 7> arguments{
      program, kWorkerMode, args.in_raw, args.calibration, config.string(),
      outputs.trajectory.string(), std::to_string(console_fd)};
  std::array<char*, 8> argv{};
  std::transform(arguments.begin(), arguments.end(), argv.begin(),
                 [](std::string& argument) { return argument.data(); });

  posix_spawn_file_actions_t actions;
  int error = ::posix_spawn_file_actions_init(&actions);
  if (error != 0) {
    throw std::system_error(error, std::generic_category(), "initialize replay worker");
  }
  error = ::posix_spawn_file_actions_adddup2(&actions, outputs.log_fd.get(), STDOUT_FILENO);
  if (error == 0) {
    error = ::posix_spawn_file_actions_adddup2(&actions, outputs.log_fd.get(), STDERR_FILENO);
  }
  pid_t child = -1;
  if (error == 0) {
    error = ::posix_spawn(&child, "/proc/self/exe", &actions, nullptr, argv.data(), environ);
  }
  ::posix_spawn_file_actions_destroy(&actions);
  if (error != 0) {
    throw std::system_error(error, std::generic_category(), "start replay worker");
  }

  const int status = wait_for_worker(child);
  if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {
    return;
  }
  schurvins_app::TrajectoryWriter::cleanup_interrupted(outputs.trajectory.parent_path().string(),
                                                       child);
  if (batch_signal != 0) {
    return;
  }
  if (WIFSIGNALED(status)) {
    throw std::runtime_error("replay worker terminated by signal " + std::to_string(WTERMSIG(status)));
  }
  throw std::runtime_error("replay worker exited with status " + std::to_string(WEXITSTATUS(status)));
}

int run_batch(const char* program, const RunnerArgs& args) {
  install_batch_signal_handlers();
  const auto configs = find_configs(args.config);
  const std::string sequence = schurvins_app::raw_sequence_name(args.in_raw);
  const std::string stamp = schurvins_app::format_local_timestamp();
  const fs::path outdir(args.outdir.empty() ? "./output" : args.outdir);
  const fs::path tum_dir = outdir / "tum";
  const fs::path log_dir = outdir / "log";
  fs::create_directories(tum_dir);
  fs::create_directories(log_dir);

  // The worker keeps this descriptor for its FPS report after redirecting stdout and stderr.
  const int fd = ::fcntl(STDOUT_FILENO, F_DUPFD, STDERR_FILENO + 1);
  if (fd < 0 && errno != EBADF) {
    throw std::system_error(errno, std::generic_category(), "duplicate batch output descriptor");
  }
  const FileDescriptor console(fd);

  std::size_t succeeded = 0;
  for (const auto& config : configs) {
    if (batch_signal != 0) {
      break;
    }
    const std::string config_name = config.filename().string();
    try {
      const std::string base_name = sequence + "_" + config.stem().string() + "_" + stamp;
      const auto outputs = reserve_outputs(tum_dir, log_dir, base_name);
      std::cout << "[Batch] Running " << config_name << " (log " << outputs.log.string() << ")"
                << std::endl;
      try {
        replay_in_child(program, args, config, outputs, console.get());
      } catch (const std::exception& e) {
        ::dprintf(outputs.log_fd.get(), "[Batch] %s\n", e.what());
        throw std::runtime_error(std::string(e.what()) + " (log " + outputs.log.string() + ")");
      }
      if (const int signal = batch_signal; signal != 0) {
        ::dprintf(outputs.log_fd.get(), "[Batch] Cancelled by signal %d\n", signal);
        break;
      }
      ++succeeded;
    } catch (const std::exception& e) {
      std::cerr << "[Batch] Failed " << config_name << ": " << e.what() << std::endl;
    }
  }

  if (const int signal = batch_signal; signal != 0) {
    std::cerr << "[Batch] Cancelled by signal " << signal << std::endl;
    return 128 + signal;
  }
  const auto failed = configs.size() - succeeded;
  std::cout << "[Batch] succeeded=" << succeeded << ", failed=" << failed << std::endl;
  if (!std::cout) {
    std::cerr << "[Batch] Could not write batch output. FPS is recorded in the replay logs."
              << std::endl;
  }
  return failed == 0 ? 0 : 1;
}

int run_worker(int argc, char** argv) {
  if (argc != 7) {
    throw std::runtime_error("invalid internal replay arguments");
  }
  const std::string_view descriptor(argv[6]);
  int console_fd = -1;
  const auto end = descriptor.data() + descriptor.size();
  const auto parsed = std::from_chars(descriptor.data(), end, console_fd);
  if (parsed.ec != std::errc{} || parsed.ptr != end ||
      (console_fd != -1 && console_fd <= STDERR_FILENO)) {
    throw std::runtime_error("invalid internal replay output descriptor");
  }

  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  schurvins_app::init_replay_logging(argv[0]);
  const RunnerArgs args{argv[2], argv[3], argv[4], {}};
  const auto config_name = fs::path(args.config).filename().string();
  const auto fps = schurvins_app::replay_raw(args, argv[5]);
  if (console_fd >= 0 &&
      ::dprintf(console_fd, "[FPS] %s vio_average_fps=%.2f, e2e_average_fps=%.2f\n",
                config_name.c_str(), fps.vio_average_fps, fps.e2e_average_fps) < 0) {
    const int error = errno;
    ::dprintf(STDERR_FILENO, "[Batch] Could not write FPS summary: %s\n", std::strerror(error));
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc > 1 && std::string_view(argv[1]) == kWorkerMode) {
      return run_worker(argc, argv);
    }

    RunnerArgs args;
    if (!schurvins_app::parse_runner_args(argc, argv, schurvins_app::ConfigSource::kDirectory, args)) {
      return 0;
    }
    return run_batch(argv[0], args);
  } catch (const std::exception& e) {
    std::cerr << "schurvins_raw_batch_runner error: " << e.what() << std::endl;
    return 1;
  }
}
