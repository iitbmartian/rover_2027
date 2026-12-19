// FlightRecorder: a ring of the last raw frames of every board, written to disk when something
// goes wrong.
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

/// One frame the recorder keeps.
struct RecordedFrame
{
  double time = 0.0;  ///< s of a steady clock
  std::string board;
  std::string direction;  ///< rx or tx
  int64_t type = 0;
  std::vector<uint8_t> data;
};

/// Keeps the newest `frames` frames of each board, rx and tx, and writes them as a snapshot.
/**
 * A snapshot is a folder `<stamp>_<reason>` in `folder` with frames.jsonl (one JSON object per
 * frame: t, board, dir, type, data as hex) and report.txt. Only the newest `keep` folders stay.
 * Writing throws std::filesystem::filesystem_error when the folder cannot be made.
 *
 * \code{.cpp}
 * const std::string folder = testing::TempDir() + "recorder_example";
 * rover_can_bus::supervisor::FlightRecorder recorder({"fr", "fl"}, 500, 10.0, folder, 5);
 * recorder.take("fr", "rx", 1.0, 4, {0, 1});
 * const std::string path = recorder.snapshot("board fr lost", "2026-12-09_10-00-00", 2.0, "text");
 * EXPECT_EQ(path, folder + "/2026-12-09_10-00-00_board_fr_lost");
 * \endcode
 */
class FlightRecorder
{
public:
  /// `frames` kept per board, `window` in s of frames a snapshot holds at most, `keep` the
  /// newest snapshots kept in `folder`.
  FlightRecorder(
    const std::vector<std::string> & boards, std::size_t frames, double window,
    std::string folder, std::size_t keep);

  /// New limits, the same as the constructor's; a ring that is longer than `frames` is cut at the
  /// next frame it takes.
  void set_limits(std::size_t frames, double window, std::size_t keep);

  /// Remembers one frame; a board that is not listed is ignored.
  void take(
    const std::string & board, const std::string & direction, double now, int64_t frame_type,
    const std::vector<uint8_t> & data);

  /// Writes the frames of the last `window` seconds and the report; returns the folder written.
  std::string snapshot(
    const std::string & reason, const std::string & stamp, double now, const std::string & report);

private:
  std::vector<RecordedFrame> recent(double now) const;
  void prune() const;

  std::vector<std::pair<std::string, std::deque<RecordedFrame>>> rings_;  ///< in board order
  std::size_t frames_;
  double window_;
  std::string folder_;
  std::size_t keep_;
};

}  // namespace rover_can_bus::supervisor
