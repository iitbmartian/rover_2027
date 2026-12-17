// A CSV file with a size limit: when full it is renamed and a new one begun. No ROS.
#pragma once

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace rover_can_bus
{

class CsvLog
{
public:
  // folder/name.csv is written, older ones are name.1.csv (newest) to name.<files - 1>.csv.
  // folder may begin with ~. Throws std::invalid_argument for a bad limit.
  CsvLog(
    const std::string & folder, const std::string & name, std::vector<std::string> header,
    int64_t max_bytes, int64_t files);

  // False when the row could not be written, error() says why. Later rows are tried again.
  bool write(const std::vector<std::string> & fields);

  // The size limit and the files kept, from the next row on. Throws std::invalid_argument as the
  // constructor.
  void set_limits(int64_t max_bytes, int64_t files);
  void flush();

  const std::string & path() const {return path_;}
  const std::string & error() const {return error_;}

private:
  static void check_limits(int64_t max_bytes, int64_t files);
  bool open();
  void rotate();
  std::string numbered(int64_t n) const;

  std::string folder_;
  std::string name_;
  std::string path_;
  std::string header_;
  int64_t max_bytes_;
  int64_t files_;
  int64_t size_ = 0;
  std::ofstream file_;
  std::string error_;
};

// A line of the file, quoted where needed, with the newline.
std::string csv_line(const std::vector<std::string> & fields);

// 2026-01-31T12:00:00.123Z
std::string utc_text(int64_t ns_since_epoch);

}  // namespace rover_can_bus
