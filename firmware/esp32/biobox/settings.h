// All tunable numbers of the BIOBOX board. Each name carries its unit.
// WiFi name and password are NOT here: they live in secrets.h (never
// committed). Every #define of this file is listed in board.yaml, and
// the ROS values are in configs/bio/biobox.yaml: a test compares them.
#ifndef FIRMWARE__ESP32__BIOBOX__SETTINGS_H_
#define FIRMWARE__ESP32__BIOBOX__SETTINGS_H_

// ---- Which box is this? 1..4. Sets the static IP (last octet =
// NET_HOST_BASE + BOX_ID).
#define BOX_ID 1

// ---- Static IP. Edit for the rover's WiFi network. The ROS side must use the
// same address for this box. Keep these outside the router's DHCP pool.
#define NET_PREFIX_1 192
#define NET_PREFIX_2 168
#define NET_PREFIX_3 0
#define NET_HOST_BASE 68  // box 1 -> .69, box 2 -> .70, box 3 -> .71, ...
#define NET_GATEWAY_4 1   // gateway = 192.168.0.1 (router address)
#define NET_SUBNET_MASK_1 255
#define NET_SUBNET_MASK_2 255
#define NET_SUBNET_MASK_3 255
#define NET_SUBNET_MASK_4 0

// ---- Sockets. The board is the TCP server on both, one client at a time.
#define FEED_PORT 5000     // camera frames, board to ROS
#define CONTROL_PORT 5001  // packets [type, length, data], both ways

// ---- Output pins (AI-Thinker ESP32-CAM), as routed by the BIOBOX V1 carrier
// PCB (J2/J3 to the relay module). 12 and 13 are SD-card pins: do not fit an SD
// card. Each pin drives one input of the 2-channel relay module; the relay
// contacts switch the 12 V loads, the pins never carry load current.
// GPIO 12 is a boot strapping pin and must be LOW while the board starts. The
// LED (harmless if it blips) is on 12, the Peltier on 13, which has no boot
// role. If the board will not boot with the relay connected, see
// docs/INTERFACE.md.
#define LED_PIN 12      // relay channel 1 (IN1): 12 V LED
#define PELTIER_PIN 13  // relay channel 2 (IN2): 12 V Peltier

// Relay polarity. The HL-52S 2-channel module is ACTIVE-LOW: a channel closes
// when its IN pin is pulled LOW. Use 0 for an active-high module. With 1, "off"
// releases the pin (high impedance) instead of driving 3.3 V, because a 3.3 V
// pin cannot fully switch off an opto-coupler that is fed from 5 V.
#define RELAY_ACTIVE_LOW 1

// ---- Command timeouts. An output that is ON switches itself OFF when no "on"
// command has arrived for this long, so a lost WiFi link or a stopped ROS node
// cannot leave it running. The controller must therefore repeat the Peltier "on"
// more often than this (see docs/INTERFACE.md). 0 = no timeout.
#define LED_COMMAND_TIMEOUT_MS 0
#define COMMAND_TIMEOUT_MS 10000  // the Peltier's

// ---- Control packets: [type, length, data], length counts the data bytes.
// The type and length of each message are the ROS layout's
// (configs/bio/biobox.yaml), a test compares them.
#define RELAY_COMMAND_TYPE 1    // ROS to board: led, peltier (0 or 1 each)
#define RELAY_COMMAND_LENGTH 2
#define STATE_REQUEST_TYPE 2    // ROS to board: token
#define STATE_REQUEST_LENGTH 1
#define STATE_TYPE 3            // board to ROS: token, led, peltier
#define STATE_LENGTH 3
#define PACKET_HEADER_BYTES 2   // type and length
#define PACKET_DATA_MAX_BYTES 8
#define PACKET_BUFFER_BYTES 64  // bytes of one TCP read kept while packets are cut out
#define REPLY_QUEUE_PACKETS 8   // state packets waiting for the socket

// ---- Camera feed: one packet per frame, at FEED_PERIOD_MS.
// [FEED_TYPE, capture_ms u32, sequence u32, jpeg_length u32, jpeg bytes], all
// numbers little endian. capture_ms is the board's uptime when the frame was
// taken.
#define FEED_TYPE 16
#define FEED_HEADER_BYTES 13
#define FEED_PERIOD_MS 1000  // 1 Hz
#define FEED_JPEG_QUALITY 10             // 0 best .. 63 worst, with the PSRAM fitted
#define FEED_JPEG_QUALITY_NO_PSRAM 12    // smaller frames, for the internal RAM
#define FEED_SEND_TIMEOUT_S 2            // a frame not sent in this time drops the client
#define FEED_IDLE_MS 20                  // the feed task waits this long for a client
#define FEED_STACK_BYTES 8192            // stack of the feed task

// ---- Control socket: bytes read from the client in one go, and the longest a reply may wait
// for a client that has stopped reading (the timeouts are checked after it).
#define CONTROL_READ_CHUNK_BYTES 32
#define CONTROL_SEND_TIMEOUT_S 1

// ---- Serial monitor speed.
#define SERIAL_BAUD 115200

// ---- Main loop period for the timeout check, in milliseconds.
#define TICK_PERIOD_MS 20

// ---- Time given to the WiFi join before it is tried again, in milliseconds.
#define WIFI_RETRY_MS 10000

#endif  // FIRMWARE__ESP32__BIOBOX__SETTINGS_H_
