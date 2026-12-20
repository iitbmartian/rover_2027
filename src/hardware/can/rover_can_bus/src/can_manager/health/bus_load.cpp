#include "rover_can_bus/can_manager/health/bus_load.hpp"

#include <algorithm>

namespace rover_can_bus
{
namespace
{

// Bits of a standard data frame without stuffing, the space to the next one included (CAN 2.0A).
constexpr double kFrameBits = 47.0;

}  // namespace

void BusLoad::add_frame(std::size_t length)
{
  window_bits_ += (kFrameBits + 8.0 * static_cast<double>(length)) * stuff_factor_;
}

double BusLoad::close(double now)
{
  const double elapsed = now - window_start_;
  const double load = std::min(1.0, window_bits_ / (static_cast<double>(bitrate_) * elapsed));
  window_bits_ = 0.0;
  window_start_ = now;
  return load;
}

}  // namespace rover_can_bus
