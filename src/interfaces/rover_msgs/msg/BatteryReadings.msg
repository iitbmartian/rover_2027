# One sample of the Daly BMS in physical units. Published by power_box_bridge of rover_health on
# health/battery, from the packet that the power box ESP32 sends.
# A value that is not known is NaN, and an integer that is not known is -1. The ESP32 sends them
# while it cannot hear the BMS, and bms_age then grows.

std_msgs/Header header         # when the bridge received the packet
float64 voltage                # V, pack voltage from the BMS
float64 current                # A, positive while discharging
float64 soc                    # 0 to 1, state of charge
float64 remaining_capacity     # Ah
int32 cycles                   # charge cycles, -1 when not known
float64[] cell_voltages        # V, cell 1 first
float64[] cell_temperatures    # degC, the hottest BMS sensor first, then the coldest
int8 charge_mos                # charge MOSFET: 1 on, 0 off, -1 when not known
int8 discharge_mos             # discharge MOSFET: 1 on, 0 off, -1 when not known
float64 bms_age                # s since the ESP32 last heard the BMS, -1 when it never has
