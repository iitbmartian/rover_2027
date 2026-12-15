# One sample of the power box in physical units. Published by power_box_bridge of rover_health on
# health/power_box, from the packet that the power box ESP32 sends.
# A value that is not known is NaN. The rails are parallel arrays: index i of rail_voltages and
# rail_currents belongs to rail_names[i]. A rail with no current sensor has NaN in rail_currents.

uint8 ALARM_OFF=0               # the buzzer is silent
uint8 ALARM_UNDER_VOLTAGE=1     # the buzzer beeps for an under-voltage
uint8 ALARM_BMS_SILENT=2        # the buzzer beeps slowly because the BMS does not answer

std_msgs/Header header          # when the bridge received the packet
string[] rail_names
float64[] rail_voltages         # V
float64[] rail_currents         # A, magnitude only: the sensor does not give the direction
float64 temperature             # degC, inside the box
float64 humidity                # %RH, inside the box
uint8 buzzer_alarm              # ALARM_OFF, ALARM_UNDER_VOLTAGE or ALARM_BMS_SILENT
uint32 sequence                 # count of the packet, 0 after an ESP32 restart
uint32 uptime                   # s since the ESP32 started
int16 wifi_rssi                 # dBm, signal strength seen by the ESP32
float64 link_loss               # 0 to 1, share of the latest packets that never arrived
