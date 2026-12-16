#include "rover_can_bus/can_bus/driver/live_timings.hpp"

namespace rover_can_bus
{

void LiveTimings::set(const DriverOptions & o)
{
  command_timeout_ns = o.command_timeout_ns;
  reconnect_ns = o.reconnect_ns;
  rx_timing = o.rx_timing;
  board_silent_ns = o.board_silent_ns;
  retry_pause_ns = o.retry_pause_ns;
  retry_for_ns = o.retry_for_ns;
  report_every_ns = o.report_every_ns;
  safe_retry_every_ns = o.safe_retry_every_ns;
  receive_wait_ns = o.receive_wait_ns;
  link_wait_ns = o.link_wait_ns;
  send_tick_min_ns = o.send_tick_min_ns;
  send_tick_max_ns = o.send_tick_max_ns;
}

}  // namespace rover_can_bus
