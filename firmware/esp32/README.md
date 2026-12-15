# ESP32

One folder per board project.

| Board | Job |
|---|---|
| [biobox](biobox/README.md) | camera frames and the LED and Peltier relays of the biobox, over Wi-Fi sockets |
| [power_box](power_box/README.md) | battery, current and climate readings and the Daly BMS, sent to the Pi over Wi-Fi |

Wi-Fi names and passwords go into a `secrets.h` that git ignores, with a `secrets.example.h` beside it.
