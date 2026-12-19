# ESP32

One folder per board project.

| Board | Job |
|---|---|
| [power_box](power_box/README.md) | battery, current and climate readings and the Daly BMS, sent to the Pi over Wi-Fi |

The power box is one sketch with a README: the pins and limits are at the top of `power_box.ino`, and the libraries, wiring, Bluetooth and Wi-Fi steps are in the README. Its Wi-Fi name, password and the address of the Pi are edited in the sketch on your own computer and never committed.
