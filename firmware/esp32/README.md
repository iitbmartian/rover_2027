# ESP32

One folder per board project.

| Board | Job |
|---|---|
| [biobox](biobox/README.md) | camera frames and the LED and Peltier relays of the biobox, over Wi-Fi sockets |
| [power_box](power_box/README.md) | battery voltage, current and climate readings, served over Wi-Fi at a fixed address, read by the Pi |

The power box is one sketch with a README: the pins and limits are at the top of `power_box.ino`, and the libraries, wiring, Bluetooth and Wi-Fi steps are in the README. Its Wi-Fi name and password are edited in the sketch on your own computer and never committed.
