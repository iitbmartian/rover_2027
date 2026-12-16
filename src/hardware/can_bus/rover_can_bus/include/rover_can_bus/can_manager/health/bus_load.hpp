// The share of the bus bandwidth that the frames of a rate window used. No ROS, time passed in.
#pragma once

#include <cstddef>
#include <cstdint>

namespace rover_can_bus
{

// Nominal frame length plus the data bits, times the bit stuffing factor, against bitrate times the
// window.
//
// Example:
//   BusLoad load(500000, 1.1, 0.0);
//   load.add_frame(8);          // for every frame on the bus
//   const double share = load.close(1.0);  // 0 to 1, for the window that ends at t = 1 s
class BusLoad
{
public:
  BusLoad(int64_t bitrate, double stuff_factor, double now)
  : bitrate_(bitrate), stuff_factor_(stuff_factor), window_start_(now) {}

  void add_frame(std::size_t length);

  // Seconds since the window began.
  double elapsed(double now) const {return now - window_start_;}

  // Ends the window and begins the next. now must be later than the start.
  double close(double now);

private:
  const int64_t bitrate_;
  const double stuff_factor_;
  double window_start_;
  double window_bits_ = 0.0;
};

}  // namespace rover_can_bus
