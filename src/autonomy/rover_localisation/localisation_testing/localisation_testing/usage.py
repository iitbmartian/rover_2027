"""The processor time and memory of the processes of one launch. No ROS here."""

import os

import psutil


def group_members(leader):
    """The processes of the process group of `leader`, without the leader, which is ros2 launch."""
    found = []
    for process in psutil.process_iter():
        try:
            if process.pid != leader and os.getpgid(process.pid) == leader:
                found.append(process)
        except (ProcessLookupError, psutil.Error):
            continue
    return found


class Usage:
    """Sample a launch started in its own process group; result() gives the average since start."""

    def __init__(self, leader, members=group_members):
        self.leader, self.members = leader, members
        self.first, self.last, self.memory = {}, {}, []

    def sample(self):
        total = 0
        for process in self.members(self.leader):
            try:
                times = process.cpu_times()
                total += process.memory_info().rss
            except psutil.Error:
                continue
            used = times.user + times.system
            self.first.setdefault(process.pid, used)
            self.last[process.pid] = used
        if total:
            self.memory.append(total)

    def result(self, wall_seconds, sim_seconds):
        """{cpu_percent of a core in wall time, cpu_ms per simulated s, memory_mb}, or None."""
        if not self.memory or wall_seconds <= 0 or sim_seconds <= 0:
            return None
        used = sum(self.last[pid] - self.first[pid] for pid in self.last)
        return {
            "cpu_percent": 100.0 * used / wall_seconds,
            "cpu_ms_per_s": 1000.0 * used / sim_seconds,
            "memory_mb": sum(self.memory) / len(self.memory) / 1e6,
        }
