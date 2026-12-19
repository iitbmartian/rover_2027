// ControllerCollector: the MCP2515 as the kernel sees it: interrupts, the irq thread, the log.
#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "fakes/fake_machine.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/controller_collector.hpp"

namespace
{

using fakes::FakeFiles;
using fakes::FakeRunner;
using rover_can_bus::supervisor::ControllerCollector;
using rover_can_bus::supervisor::ControllerOptions;
using rover_can_bus::supervisor::Level;

const char kHeader[] = "           CPU0       CPU1       CPU2       CPU3\n";
const char kPs[] = "ps -eo pid,cls,rtprio,comm";
const char kDmesg[] = "dmesg --since -60 seconds";
const char kProc[] = "/proc/interrupts";

std::string interrupts(int count)
{
  char number[16];
  std::snprintf(number, sizeof(number), "%11d", count);
  return std::string(kHeader) + " 37:" + number +
         "          0          0          0  pinctrl-rp1  25 Edge      mcp251x\n" +
         "  1:       5000          0          0          0  GICv3  27 Level     arch_timer\n";
}

std::string ps_output(const std::string & priority = "85", const std::string & cls = "FF")
{
  return "  PID CLS RTPRIO COMM\n  101  " + cls + "     " + priority + " irq/37-mcp251x\n" +
         "  102  TS      - bash\n";
}

ControllerOptions options(int64_t irq_priority = 85, bool kernel_log = false)
{
  return ControllerOptions{irq_priority, 5.0, kernel_log, 3, 60.0, 3.0};
}

TEST(ControllerCollector, the_interrupt_count_and_its_rate_are_shown)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1000);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  ControllerCollector c("can0", files, runner, options());
  c.collect(0.0, false);
  files.files[kProc] = interrupts(1500);
  const auto report = c.collect(2.0, false);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.values.text("ctrl_interrupts"), "1500");
  EXPECT_EQ(report.values.text("ctrl_interrupt_rate"), "250.0");
}

TEST(ControllerCollector, a_flat_line_while_boards_are_silent_is_a_warning)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1000);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  ControllerCollector c("can0", files, runner, options());
  EXPECT_EQ(c.collect(0.0, true).level, Level::kOk);
  const auto report = c.collect(6.0, true);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(
    report.text,
    "no mcp251x interrupt for 6 s while boards are silent: "
    "check the wiring, the crystal and the interrupt pin");
}

TEST(ControllerCollector, a_flat_line_with_every_board_healthy_is_fine)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1000);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  ControllerCollector c("can0", files, runner, options());
  c.collect(0.0, false);
  EXPECT_EQ(c.collect(60.0, false).level, Level::kOk);
}

TEST(ControllerCollector, a_rising_count_resets_the_flat_line)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1000);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  ControllerCollector c("can0", files, runner, options());
  c.collect(0.0, true);
  files.files[kProc] = interrupts(1001);
  c.collect(4.0, true);
  EXPECT_EQ(c.collect(8.0, true).level, Level::kOk);  // 4 s since the count last moved
}

TEST(ControllerCollector, the_irq_thread_priority_is_compared_with_configs)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output("50"));
  const auto report = ControllerCollector("can0", files, runner, options()).collect(0.0, false);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text,
      "irq thread priority is 50, configs say 85: activate the driver, it sets it");
  EXPECT_EQ(report.values.text("ctrl_irq_priority"), "50");
}

TEST(ControllerCollector, a_matching_priority_is_ok_and_zero_means_leave_it)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  EXPECT_EQ(
    ControllerCollector("can0", files, runner, options()).collect(0.0, false)
    .values.text("ctrl_irq_priority"),
    "85");
  FakeRunner other;
  other.answer(kPs, 0, ps_output("10"));
  const auto report = ControllerCollector("can0", files, other, options(0)).collect(0.0, false);
  EXPECT_EQ(report.level, Level::kOk);
}

TEST(ControllerCollector, no_mcp251x_is_not_available)
{
  FakeFiles files;
  files.files[kProc] = std::string(kHeader) + "  1: 5 0 0 0 GICv3 arch_timer\n";
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  const auto report = ControllerCollector("can0", files, runner, options()).collect(0.0, false);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(
    report.values.text("ctrl_interrupts"),
    "n/a (no mcp251x line in /proc/interrupts: no MCP2515 here)");
}

TEST(ControllerCollector, no_proc_file_is_not_available)
{
  FakeFiles files;
  FakeRunner runner;
  const auto report = ControllerCollector("can0", files, runner, options()).collect(0.0, false);
  EXPECT_EQ(
    report.values.text("ctrl_interrupts"), "n/a (no /proc/interrupts on this machine)");
  EXPECT_EQ(report.values.text("ctrl_irq_priority"), "n/a (ps is not installed)");
}

TEST(ControllerCollector, the_kernel_log_is_off_by_default)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  const auto report = ControllerCollector("can0", files, runner, options()).collect(0.0, false);
  EXPECT_FALSE(report.values.has("ctrl_kernel_log"));
  for (const std::string & call : runner.calls) {
    EXPECT_NE(call, kDmesg);
  }
}

TEST(ControllerCollector, the_last_can_lines_of_the_kernel_log_when_on)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  runner.answer(
    kDmesg, 0,
    "[1] usb: x\n[2] mcp251x spi0.0 can0: link up\n[3] other\n[4] can0: bus-off\n"
    "[5] mcp251x: tx timeout\n[6] x\n");
  const auto report =
    ControllerCollector("can0", files, runner, options(85, true)).collect(0.0, false);
  EXPECT_EQ(
    report.values.text("ctrl_kernel_log"),
    "[2] mcp251x spi0.0 can0: link up | [4] can0: bus-off | [5] mcp251x: tx timeout");
}

TEST(ControllerCollector, a_kernel_log_that_needs_permission_says_so)
{
  FakeFiles files;
  files.files[kProc] = interrupts(1);
  FakeRunner runner;
  runner.answer(kPs, 0, ps_output());
  runner.answer(kDmesg, 1, "dmesg: read kernel buffer failed: Operation not permitted");
  const auto report =
    ControllerCollector("can0", files, runner, options(85, true)).collect(0.0, false);
  EXPECT_EQ(
    report.values.text("ctrl_kernel_log"),
    "n/a (dmesg needs permission: sudo sysctl kernel.dmesg_restrict=0)");
}

}  // namespace
