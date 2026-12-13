"""ControllerCollector: the MCP2515 as the kernel sees it: interrupts, the irq thread, the log."""

import pytest
from fake_machine import FakeFiles, FakeRunner
from rover_can_supervisor.collectors.controller import ControllerCollector

pytestmark = pytest.mark.unit

HEADER = "           CPU0       CPU1       CPU2       CPU3\n"


def interrupts(count):
    return (
        HEADER
        + f" 37:{count:11d}          0          0          0  pinctrl-rp1  25 Edge      mcp251x\n"
        + ("  1:       5000          0          0          0  GICv3  27 Level     arch_timer\n")
    )


PS = "ps -eo pid,cls,rtprio,comm"
DMESG = "dmesg --since -60 seconds"


def ps_output(priority=85, cls="FF"):
    return (
        f"  PID CLS RTPRIO COMM\n  101  {cls}     {priority} irq/37-mcp251x\n"
        "  102  TS      - bash\n"
    )


def collector(files, runner=None, **given):
    options = {
        "irq_priority": 85,
        "flat_after": 5.0,
        "kernel_log": False,
        "log_lines": 3,
        "log_window": 60.0,
        "command_limit": 3.0,
    }
    options.update(given)
    return ControllerCollector(
        "can0", FakeFiles(files), runner or FakeRunner({PS: (0, ps_output())}), **options
    )


def test_the_interrupt_count_and_its_rate_are_shown():
    c = collector({"/proc/interrupts": interrupts(1000)})
    c.collect(0.0, False)
    c._files.files["/proc/interrupts"] = interrupts(1500)
    report = c.collect(2.0, False)
    assert report.level == "ok"
    assert report.values["ctrl_interrupts"] == "1500"
    assert report.values["ctrl_interrupt_rate"] == "250.0"


def test_a_flat_line_while_boards_are_silent_is_a_warning():
    c = collector({"/proc/interrupts": interrupts(1000)})
    assert c.collect(0.0, True).level == "ok"
    report = c.collect(6.0, True)
    assert report.level == "warn"
    assert report.text == (
        "no mcp251x interrupt for 6 s while boards are silent: "
        "check the wiring, the crystal and the interrupt pin"
    )


def test_a_flat_line_with_every_board_healthy_is_fine():
    c = collector({"/proc/interrupts": interrupts(1000)})
    c.collect(0.0, False)
    assert c.collect(60.0, False).level == "ok"


def test_a_rising_count_resets_the_flat_line():
    c = collector({"/proc/interrupts": interrupts(1000)})
    c.collect(0.0, True)
    c._files.files["/proc/interrupts"] = interrupts(1001)
    c.collect(4.0, True)
    assert c.collect(8.0, True).level == "ok"  # 4 s since the count last moved


def test_the_irq_thread_priority_is_compared_with_configs():
    report = collector(
        {"/proc/interrupts": interrupts(1)}, FakeRunner({PS: (0, ps_output(priority=50))})
    ).collect(0.0, False)
    assert report.level == "warn"
    assert (
        report.text == "irq thread priority is 50, configs say 85: activate the driver, it sets it"
    )
    assert report.values["ctrl_irq_priority"] == "50"


def test_a_matching_priority_is_ok_and_zero_means_leave_it():
    assert (
        collector({"/proc/interrupts": interrupts(1)})
        .collect(0.0, False)
        .values["ctrl_irq_priority"]
        == "85"
    )
    report = collector(
        {"/proc/interrupts": interrupts(1)},
        FakeRunner({PS: (0, ps_output(priority=10))}),
        irq_priority=0,
    ).collect(0.0, False)
    assert report.level == "ok"


def test_no_mcp251x_is_not_available():
    report = collector({"/proc/interrupts": HEADER + "  1: 5 0 0 0 GICv3 arch_timer\n"}).collect(
        0.0, False
    )
    assert report.level == "ok"
    assert (
        report.values["ctrl_interrupts"]
        == "n/a (no mcp251x line in /proc/interrupts: no MCP2515 here)"
    )


def test_no_proc_file_is_not_available():
    report = collector({}, FakeRunner()).collect(0.0, False)
    assert report.values["ctrl_interrupts"] == "n/a (no /proc/interrupts on this machine)"
    assert report.values["ctrl_irq_priority"] == "n/a (ps is not installed)"


def test_the_kernel_log_is_off_by_default():
    runner = FakeRunner({PS: (0, ps_output())})
    report = collector({"/proc/interrupts": interrupts(1)}, runner).collect(0.0, False)
    assert "ctrl_kernel_log" not in report.values
    assert DMESG not in runner.calls


def test_the_last_can_lines_of_the_kernel_log_when_on():
    log = (
        "[1] usb: x\n[2] mcp251x spi0.0 can0: link up\n[3] other\n[4] can0: bus-off\n"
        "[5] mcp251x: tx timeout\n[6] x\n"
    )
    runner = FakeRunner({PS: (0, ps_output()), DMESG: (0, log)})
    report = collector({"/proc/interrupts": interrupts(1)}, runner, kernel_log=True).collect(
        0.0, False
    )
    assert (
        report.values["ctrl_kernel_log"]
        == "[2] mcp251x spi0.0 can0: link up | [4] can0: bus-off | [5] mcp251x: tx timeout"
    )


def test_a_kernel_log_that_needs_permission_says_so():
    runner = FakeRunner(
        {
            PS: (0, ps_output()),
            DMESG: (1, "dmesg: read kernel buffer failed: Operation not permitted"),
        }
    )
    report = collector({"/proc/interrupts": interrupts(1)}, runner, kernel_log=True).collect(
        0.0, False
    )
    assert (
        report.values["ctrl_kernel_log"]
        == "n/a (dmesg needs permission: sudo sysctl kernel.dmesg_restrict=0)"
    )
