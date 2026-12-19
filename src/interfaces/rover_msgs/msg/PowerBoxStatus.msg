# One sample of the power box in physical units: what a person reading it needs. Published by
# power_box_bridge of rover_health on health/power_box, from the packet that the power box ESP32
# serves. A value that is not known is NaN.
# It replaces PowerBoxReadings and BatteryReadings, which nothing publishes any more. They stay
# in rover_msgs because messages are append only.

std_msgs/Header header          # when the bridge received the packet
float64 current                 # A, magnitude only: the sensor does not give the direction
float64 battery_voltage         # V, at the battery pin of the box
float64 temperature             # degC, inside the box
float64 humidity                # %RH, inside the box
