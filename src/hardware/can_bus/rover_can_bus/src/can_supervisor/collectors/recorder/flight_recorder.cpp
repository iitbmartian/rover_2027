// FlightRecorder: rings of frames, written as JSON lines with a report beside them.
#include "rover_can_bus/can_supervisor/collectors/recorder/flight_recorder.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

namespace fs = std::filesystem;

// The reason as a folder name: every run of other characters than letters and digits is one _.
std::string slug_of(const std::string & reason)
{
  std::string slug;
  for (const char c : reason) {
    if (std::isalnum(static_cast<unsigned char>(c)) != 0 && static_cast<unsigned char>(c) < 128) {
      slug += c;
    } else if (slug.empty() || slug.back() != '_') {
      slug += '_';
    }
  }
  const std::size_t first = slug.find_first_not_of('_');
  if (first == std::string::npos) {
    return "";
  }
  return slug.substr(first, slug.find_last_not_of('_') - first + 1);
}

// A JSON string, escaped as Python's json.dumps escapes the characters below 128.
std::string quoted(const std::string & text)
{
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out += std::string("\\") + c;
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c == '\t') {
      out += "\\t";
    } else if (c == '\b') {
      out += "\\b";
    } else if (c == '\f') {
      out += "\\f";
    } else if (static_cast<unsigned char>(c) < 0x20) {
      char code[8];
      std::snprintf(code, sizeof(code), "\\u%04x", static_cast<unsigned>(c));
      out += code;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

std::string hex_of(const std::vector<uint8_t> & data)
{
  static const char kDigits[] = "0123456789abcdef";
  std::string out;
  for (const uint8_t byte : data) {
    out += kDigits[byte >> 4];
    out += kDigits[byte & 0x0F];
  }
  return out;
}

std::string json_line(const RecordedFrame & frame)
{
  std::string line = "{\"t\": " + shortest(frame.time);
  line += ", \"board\": " + quoted(frame.board);
  line += ", \"dir\": " + quoted(frame.direction);
  line += ", \"type\": " + std::to_string(frame.type);
  line += ", \"data\": " + quoted(hex_of(frame.data));
  return line + "}";
}

}  // namespace

FlightRecorder::FlightRecorder(
  const std::vector<std::string> & boards, std::size_t frames, double window, std::string folder,
  std::size_t keep)
: frames_(frames), window_(window), folder_(std::move(folder)), keep_(keep)
{
  for (const std::string & board : boards) {
    rings_.emplace_back(board, std::deque<RecordedFrame>());
  }
}

void FlightRecorder::set_limits(std::size_t frames, double window, std::size_t keep)
{
  frames_ = frames;
  window_ = window;
  keep_ = keep;
}

void FlightRecorder::take(
  const std::string & board, const std::string & direction, double now, int64_t frame_type,
  const std::vector<uint8_t> & data)
{
  for (auto & [name, ring] : rings_) {
    if (name != board) {
      continue;
    }
    ring.push_back(RecordedFrame{now, board, direction, frame_type, data});
    while (ring.size() > frames_) {
      ring.pop_front();
    }
    return;
  }
}

std::string FlightRecorder::snapshot(
  const std::string & reason, const std::string & stamp, double now, const std::string & report)
{
  const fs::path target = fs::path(folder_) / (stamp + "_" + slug_of(reason));
  fs::create_directories(target);
  std::ofstream frames(target / "frames.jsonl", std::ios::trunc);
  for (const RecordedFrame & frame : recent(now)) {
    frames << json_line(frame) << "\n";
  }
  std::ofstream text(target / "report.txt", std::ios::trunc);
  text << "reason: " << reason << "\n" << report << "\n";
  frames.close();
  text.close();
  prune();
  return target.string();
}

std::vector<RecordedFrame> FlightRecorder::recent(double now) const
{
  // board by board in board order, each board's frames by time: one board's frames read together
  std::vector<RecordedFrame> found;
  for (const auto & entry : rings_) {
    std::vector<RecordedFrame> board;
    for (const RecordedFrame & frame : entry.second) {
      if (now - frame.time <= window_) {
        board.push_back(frame);
      }
    }
    const auto earlier = [](const RecordedFrame & a, const RecordedFrame & b) {
        return a.time < b.time;
      };
    std::stable_sort(board.begin(), board.end(), earlier);
    found.insert(found.end(), board.begin(), board.end());
  }
  return found;
}

void FlightRecorder::prune() const
{
  std::vector<fs::path> folders;
  std::error_code failed;
  for (const fs::directory_entry & entry : fs::directory_iterator(folder_, failed)) {
    if (entry.is_directory(failed)) {
      folders.push_back(entry.path());
    }
  }
  std::sort(folders.begin(), folders.end());
  const std::size_t extra = folders.size() > keep_ ? folders.size() - keep_ : 0;
  for (std::size_t i = 0; i < extra; ++i) {
    fs::remove_all(folders[i], failed);  // one that cannot go stays
  }
}

}  // namespace rover_can_bus::supervisor
