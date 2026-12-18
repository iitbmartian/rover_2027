# ESP32

One folder per board project.

| Board | Job |
|---|---|
| [power_box](power_box/power_box.ino) | battery, current and climate readings and the Daly BMS, sent to the Pi over Wi-Fi |

The power box is one sketch: pins, limits, wiring notes and build command are at the top of `power_box.ino`. Its Wi-Fi name, password and the address of the Pi are edited in the sketch on your own computer and never committed.
