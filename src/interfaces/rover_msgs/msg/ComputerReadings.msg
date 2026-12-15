# One sample of one computer (the Pi, a Jetson, a NUC, a laptop). Published by computer_monitor of
# rover_health on health/computers/<name>, with the same fields on every computer.
# A value that the computer does not have is NaN. The flags are false where the computer has
# no such flag. Arrays are parallel: temperatures[i] belongs to temperature_names[i], and
# voltages[i] to voltage_names[i].

std_msgs/Header header              # when the monitor read the computer
string name                         # pi, jetson or nuc, from configs/health/computers.yaml
float64 cpu_temperature             # degC, the hottest sensor that matches the CPU pattern
string[] temperature_names          # sensor names, such as cpu-thermal
float64[] temperatures              # degC
float64 cpu_frequency               # MHz
bool throttled                      # the firmware is throttling the CPU now
bool under_voltage                  # the firmware sees an under-voltage now
bool under_voltage_since_boot       # an under-voltage happened since the computer started
float64 load_1m                     # load average over one minute
float64 memory_used                 # 0 to 1
float64 disk_used                   # 0 to 1, of the root file system
float64 uptime                      # s
string[] voltage_names              # supply rails, such as EXT5V_V
float64[] voltages                  # V
