#include "schurvins_app/trajectory_writer.hpp"

#include <cerrno>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

namespace schurvins_app {
namespace {

namespace fs = std::filesystem;
constexpr int64_t kNanos = 1000000000LL;
constexpr char kTemporarySuffix[] = "XXXXXX";

std::string temporary_file_prefix(pid_t process_id) {
  return ".schurvins_trajectory_" + std::to_string(process_id) + "_";
}

}  // namespace

std::string format_local_timestamp() {
  const std::time_t now = std::time(nullptr);
  std::tm local_tm{};
  if (::localtime_r(&now, &local_tm) == nullptr) {
    throw std::runtime_error("failed to query local system time");
  }
  char buf[32];
  if (std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &local_tm) == 0) {
    throw std::runtime_error("failed to format local timestamp");
  }
  return std::string(buf);
}

std::string raw_sequence_name(const std::string& raw_dir) {
  std::string trimmed = raw_dir;
  while (trimmed.size() > 1 && (trimmed.back() == '/' || trimmed.back() == '\\')) {
    trimmed.pop_back();
  }
  std::error_code ec;
  fs::path p = fs::weakly_canonical(fs::path(trimmed), ec);
  if (ec || p.filename().empty()) {
    p = fs::path(trimmed);
  }
  std::string name = p.filename().string();
  if (name.empty() || name == "." || name == "..") {
    name = "raw";
  }
  return name;
}

std::string resolve_trajectory_output_path(const std::string& in_raw_dir,
                                           const std::string& outdir) {
  const std::string dir_name = raw_sequence_name(in_raw_dir);
  const std::string stamp = format_local_timestamp();
  const std::string stem = dir_name + "_schurvins_" + stamp;
  const std::string filename = stem + ".txt";

  if (outdir.empty()) {
    const fs::path default_dir = fs::current_path() / "output" / stem;
    return (default_dir / filename).string();
  }
  return (fs::path(outdir) / filename).string();
}

TrajectoryWriter::TrajectoryWriter(const std::string& output_path) {
  if (output_path.empty()) {
    throw std::runtime_error("empty trajectory output path");
  }
  const fs::path path(output_path);
  output_ = path.string();

  const fs::path parent = path.has_parent_path() ? path.parent_path() : fs::path(".");
  std::error_code ec;
  fs::create_directories(parent, ec);
  if (ec) {
    throw fs::filesystem_error("create trajectory parent directory", parent, ec);
  }
  if (!fs::is_directory(parent)) {
    throw std::runtime_error("trajectory parent path is not a directory: " + parent.string());
  }

  const std::string pattern =
      (parent / (temporary_file_prefix(::getpid()) + kTemporarySuffix)).string();
  std::vector<char> buffer(pattern.begin(), pattern.end());
  buffer.push_back('\0');
  const int fd = ::mkstemp(buffer.data());
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(),
                            "create temporary trajectory file near " + output_);
  }
  temporary_ = buffer.data();
  file_ = ::fdopen(fd, "w");
  if (!file_) {
    const int err = errno;
    ::close(fd);
    cleanup();
    throw std::system_error(err, std::generic_category(), "open temporary trajectory file");
  }
}

TrajectoryWriter::~TrajectoryWriter() {
  cleanup();
}

void TrajectoryWriter::cleanup_interrupted(const std::string& directory, pid_t process_id) {
  const std::string prefix = temporary_file_prefix(process_id);
  std::error_code error;
  for (fs::directory_iterator entry(directory, error), end;
       !error && entry != end; entry.increment(error)) {
    const std::string name = entry->path().filename().string();
    if (name.size() == prefix.size() + sizeof(kTemporarySuffix) - 1 &&
        name.compare(0, prefix.size(), prefix) == 0) {
      std::error_code remove_error;
      if (fs::is_regular_file(entry->symlink_status(remove_error))) {
        fs::remove(entry->path(), remove_error);
      }
    }
  }
}

void TrajectoryWriter::cleanup() noexcept {
  if (file_) {
    std::fclose(file_);
    file_ = nullptr;
  }
  if (!temporary_.empty()) {
    ::unlink(temporary_.c_str());
    temporary_.clear();
  }
}

void TrajectoryWriter::write(int64_t timestamp_ns, const Eigen::Vector3d& position,
                             const Eigen::Quaterniond& orientation) {
  if (timestamp_ns < 0) {
    throw std::runtime_error("invalid negative trajectory timestamp");
  }
  if (!file_ || committed_) {
    throw std::runtime_error("trajectory file is not open for writing");
  }

  Eigen::Quaterniond q = orientation.normalized();
  std::ostringstream row;
  row.imbue(std::locale::classic());
  row << (timestamp_ns / kNanos) << '.' << std::setfill('0') << std::setw(9)
      << (timestamp_ns % kNanos) << std::setfill(' ') << ' ' << std::setprecision(17)
      << position.x() << ' ' << position.y() << ' ' << position.z() << ' '
      << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  const std::string text = row.str();
  if (std::fwrite(text.data(), 1, text.size(), file_) != text.size()) {
    const int err = errno ? errno : EIO;
    throw std::system_error(err, std::generic_category(), "write trajectory file " + output_);
  }
  ++count_;
}

void TrajectoryWriter::prepare() {
  if (!file_) {
    throw std::runtime_error("trajectory file is not open for syncing");
  }
  if (std::fflush(file_) != 0 || std::ferror(file_)) {
    const int err = errno ? errno : EIO;
    cleanup();
    throw std::system_error(err, std::generic_category(), "flush trajectory file " + output_);
  }
  if (::fsync(::fileno(file_)) != 0) {
    const int err = errno;
    cleanup();
    throw std::system_error(err, std::generic_category(), "sync trajectory file " + output_);
  }
  std::FILE* f = file_;
  file_ = nullptr;
  if (std::fclose(f) != 0) {
    const int err = errno;
    cleanup();
    throw std::system_error(err, std::generic_category(), "close trajectory file " + output_);
  }
}

void TrajectoryWriter::commit(bool allow_collision_suffix) {
  if (committed_ || temporary_.empty()) {
    throw std::runtime_error("trajectory file cannot be committed");
  }
  if (file_) {
    prepare();
  }

  const fs::path requested_path(output_);
  std::string candidate = output_;
  for (std::size_t suffix = 1;
       ::renameat2(AT_FDCWD, temporary_.c_str(), AT_FDCWD, candidate.c_str(), RENAME_NOREPLACE) != 0;
       ++suffix) {
    const int err = errno;
    if (err != EEXIST || !allow_collision_suffix) {
      throw std::system_error(err, std::generic_category(), "publish trajectory file " + candidate);
    }
    candidate = (requested_path.parent_path() /
                 (requested_path.stem().string() + "_" + std::to_string(suffix) +
                  requested_path.extension().string())).string();
  }
  output_.swap(candidate);
  temporary_.clear();
  committed_ = true;
}

}  // namespace schurvins_app
