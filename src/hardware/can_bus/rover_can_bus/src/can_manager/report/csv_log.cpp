#include "rover_can_bus/can_manager/report/csv_log.hpp"

#include <time.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <system_error>

namespace rover_can_bus
{

namespace fs = std::filesystem;

std::string csv_line(const std::vector<std::string> & fields)
{
  std::string line;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    line += i == 0 ? "" : ",";
    if (fields[i].find_first_of(",\"\r\n") == std::string::npos) {
      line += fields[i];
      continue;
    }
    line += '"';
    for (const char c : fields[i]) {
      line += c == '"' ? "\"\"" : std::string(1, c == '\n' || c == '\r' ? ' ' : c);
    }
    line += '"';
  }
  return line + "\n";
}

std::string utc_text(int64_t ns_since_epoch)
{
  const time_t seconds = static_cast<time_t>(ns_since_epoch / 1000000000);
  tm parts{};
  gmtime_r(&seconds, &parts);
  char date[32];
  std::strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &parts);
  char text[48];
  std::snprintf(
    text, sizeof(text), "%s.%03dZ", date,
    static_cast<int>(ns_since_epoch / 1000000 % 1000));
  return text;
}

CsvLog::CsvLog(
  const std::string & folder, const std::string & name, std::vector<std::string> header,
  int64_t max_bytes, int64_t files)
: folder_(folder), name_(name), header_(csv_line(header)), max_bytes_(max_bytes), files_(files)
{
  check_limits(max_bytes, files);
  const char * home = std::getenv("HOME");
  if (!folder_.empty() && folder_[0] == '~' && home != nullptr) {
    folder_ = home + folder_.substr(1);
  }
  path_ = numbered(0);
}

void CsvLog::check_limits(int64_t max_bytes, int64_t files)
{
  if (max_bytes < 1024) {
    throw std::invalid_argument("log_max_bytes: " + std::to_string(max_bytes) + " is below 1024");
  }
  if (files < 1 || files > 1000) {
    throw std::invalid_argument("log_files: " + std::to_string(files) + " is not in 1 to 1000");
  }
}

void CsvLog::set_limits(int64_t max_bytes, int64_t files)
{
  check_limits(max_bytes, files);
  max_bytes_ = max_bytes;
  files_ = files;
}

std::string CsvLog::numbered(int64_t n) const
{
  return (fs::path(folder_) / (name_ + (n == 0 ? "" : "." + std::to_string(n)) + ".csv")).string();
}

bool CsvLog::open()
{
  std::error_code failed;
  fs::create_directories(folder_, failed);
  file_.clear();
  file_.open(path_, std::ios::app);
  if (!file_) {
    error_ = "cannot open " + path_;
    return false;
  }
  const auto size = fs::file_size(path_, failed);
  size_ = failed ? 0 : static_cast<int64_t>(size);
  if (size_ == 0) {
    file_ << header_;
    size_ = static_cast<int64_t>(header_.size());
  }
  return true;
}

void CsvLog::rotate()
{
  file_.close();
  std::error_code failed;  // a file that is not there is fine
  fs::remove(numbered(files_ - 1), failed);
  for (int64_t n = files_ - 2; n >= 0; --n) {
    fs::rename(numbered(n), numbered(n + 1), failed);
  }
}

bool CsvLog::write(const std::vector<std::string> & fields)
{
  const std::string line = csv_line(fields);
  if (!file_.is_open() && !open()) {
    return false;
  }
  const auto length = static_cast<int64_t>(line.size());
  // a file with only the header takes any row, however long
  if (size_ + length > max_bytes_ && size_ > static_cast<int64_t>(header_.size())) {
    rotate();
    if (!open()) {
      return false;
    }
  }
  file_ << line;
  if (!file_) {
    error_ = "cannot write " + path_;
    file_.close();
    return false;
  }
  size_ += length;
  error_.clear();
  return true;
}

void CsvLog::flush()
{
  if (file_.is_open()) {
    file_.flush();
  }
}

}  // namespace rover_can_bus
