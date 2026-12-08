# Project and build

Official: <https://docs.espressif.com/projects/arduino-esp32/en/latest/> and
<https://arduino.github.io/arduino-cli/latest/>

## Sketch layout (arduino-cli)

The folder and its main `.ino` share one name.

```text
sensor_node/
  sensor_node.ino     setup() and loop()
  settings.h          pins, periods, ids
  secrets.h           git ignores it
  secrets.example.h
  partitions.csv      optional, used automatically
  sketch.yaml         pinned versions
  src/                subfolders of .h and .cpp, compiled recursively
    limits/limits.h
    limits/limits.cpp
```

- Include with a relative path: `#include "src/limits/limits.h"`.
- A `.cpp` file starts with `#include <Arduino.h>` when it uses Arduino types or functions.
- The build generates prototypes for `.ino` functions only. Declare `.cpp` functions in a header.
- Declare shared globals `extern` in a header and define them in one `.cpp`.

## PlatformIO layout

```text
sensor_node/
  platformio.ini
  src/main.cpp        starts with #include <Arduino.h>, declares functions before use
  include/            shared headers
  lib/                private libraries, one folder each
  test/               unit tests
  data/               files for the LittleFS image
```

## Pin versions

`sketch.yaml`:

```yaml
profiles:
  devkit:
    fqbn: esp32:esp32:esp32
    platforms:
      - platform: esp32:esp32 (3.3.13)
        platform_index_url: https://espressif.github.io/arduino-esp32/package_esp32_index.json
    libraries:
      - ArduinoJson (7.4.3)
default_profile: devkit
```

A profile build uses only the listed libraries, so list their dependencies too.

`platformio.ini`:

```ini
[env:devkit]
platform = espressif32@8.0.0      ; Arduino core 3.3.12
board = esp32dev
framework = arduino
monitor_speed = 115200
monitor_filters = esp32_exception_decoder
lib_deps =
  bblanchon/ArduinoJson@7.4.3
```

`espressif32@9.0.0` carries core 4.0.0, and 6.x carries core 2.x. An unpinned `platform` can change the core under
the project at the next install.

## Commands

| Job | arduino-cli | PlatformIO |
|---|---|---|
| install core | `arduino-cli core install esp32:esp32@3.3.13` | done by the first build |
| install library | `arduino-cli lib install "ArduinoJson@7.4.3"` | `lib_deps` |
| build | `arduino-cli compile .` | `pio run` |
| list ports | `arduino-cli board list` | `pio device list` |
| upload (person) | `arduino-cli upload -p COM5 .` | `pio run -t upload` |
| serial monitor | `arduino-cli monitor -p COM5 -c baudrate=115200` | `pio device monitor` |
| clean build | `arduino-cli compile --clean .` | `pio run -t clean` |

Before the first `core install`, add the index once:

```bash
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
```

Without a profile, give the board: `--fqbn esp32:esp32:esp32`. Board options follow it:
`esp32:esp32:esp32:PartitionScheme=min_spiffs,DebugLevel=debug`.
List them with `arduino-cli board details -b esp32:esp32:esp32`.

Offline work needs the core, toolchain and libraries installed beforehand. Build once while online.

## Build-time choices

One project for several boards that differ in an id:

```bash
arduino-cli compile --build-property "compiler.cpp.extra_flags=-DNODE_ID=3" .
```

In PlatformIO, use one `[env:...]` each with `build_flags = -DNODE_ID=3`. In code, stop the build with `#error` when `NODE_ID` is undefined.

## Partitions (4 MB flash)

| Scheme (`PartitionScheme=`) | App size | OTA | File system |
|---|---|---|---|
| `default` | 1.25 MB, two slots | yes | 1.4 MB |
| `min_spiffs` | 1.9 MB, two slots | yes | 128 KB |
| `huge_app` | 3 MB, one slot | USB upload only | 896 KB |

"Sketch too big" is common with Wi-Fi plus BLE: choose `min_spiffs` to keep OTA.

PlatformIO: `board_build.partitions = min_spiffs.csv`, `board_build.filesystem = littlefs`.

A custom `partitions.csv`:

```csv
# Name,   Type, SubType,  Offset,   Size
nvs,      data, nvs,      0x9000,   0x5000
otadata,  data, ota,      0xe000,   0x2000
app0,     app,  ota_0,    0x10000,  0x1E0000
app1,     app,  ota_1,    0x1F0000, 0x1E0000
spiffs,   data, spiffs,   0x3D0000, 0x20000
coredump, data, coredump, 0x3F0000, 0x10000
```

App partitions start on a 64 KB boundary. LittleFS uses the partition named `spiffs`. A new table reaches the board
by USB upload, and moving or shrinking a data partition loses its contents. With arduino-cli, a custom table with
a larger app partition than the board default also needs `--build-property upload.maximum_size=<app bytes>`.
