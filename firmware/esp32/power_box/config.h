// The power box's values, kept by hand. board.yaml holds the same, and a test compares the two.
// No chip header here: the logic in src/ includes this file and also runs on a PC.
#pragma once

// ---- the link to the Pi (configs/health/power_box.yaml holds the same port, version and cells)
#define UDP_PORT 4210                // PLACEHOLDER: confirm with the Pi's setup
#define PACKET_VERSION 1             // the number after "PB" in every line
#define CELL_COUNT 6                 // cells of the 6S Daly BMS
#define SEND_PERIOD_MS 1000          // one packet a second (owner)
#define WIFI_RETRY_MS 30000          // ms the link stays down before a fresh join; over the join and DHCP time

// ---- pins of the DOIT ESP32 DEVKIT V1 (owner's wiring: connector pin in brackets)
#define PIN_CURRENT_SENSOR 34        // [J2_5] current sensor voltage, ADC1, input only
#define PIN_BATTERY_VOLTS 35         // [J2_6] battery voltage behind a divider, ADC1, input only
#define PIN_DHT 4                    // [J3_13] DHT11 data
#define PIN_BUZZER_A 25              // first buzzer
#define PIN_BUZZER_B 26              // second buzzer

// ---- readings
#define SENSOR_FACTOR 1.5151515      // sensor volts = pin volts x 2.5 / 1.65 (owner)
#define BATTERY_FACTOR 11.0          // battery volts = pin volts x 11, the divider (owner)
#define ADC_PERIOD_MS 100            // ms between two reads of the two ADC pins
#define DHT_PERIOD_MS 2000           // ms between two DHT11 reads; the part needs over 1 s

// ---- the BMS over BLE (brief of the Daly BMS)
#define BMS_NAME_PREFIX "DL-"        // the module is named DL-xxxxxxxx
#define BMS_REQUEST_GAP_MS 200       // ms between two requests of one round
#define BMS_POLL_PERIOD_MS 2000      // ms between two rounds
#define BMS_SCAN_SECONDS 5           // seconds of one scan
#define BMS_RECONNECT_MS 5000        // ms to wait after a failed connection
#define BMS_TIMEOUT_MS 10000         // PLACEHOLDER: no frame for this long means the BMS is silent

// ---- the buzzers
#define ALARM_VOLTS 21.0             // V, beep when the pack is under this (owner)
#define ALARM_HYSTERESIS_V 0.5       // PLACEHOLDER: V above ALARM_VOLTS that ends the alarm
#define ALARM_DEBOUNCE_MS 3000       // PLACEHOLDER: ms under the limit before the alarm starts
#define BEEP_ON_MS 500               // 1 Hz beep: 0.5 s on (owner)
#define BEEP_OFF_MS 500              // 0.5 s off (owner)
#define SILENT_BEEP_ON_MS 200        // PLACEHOLDER: slower pattern when only the battery pin can warn
#define SILENT_BEEP_OFF_MS 1800      // PLACEHOLDER
