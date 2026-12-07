# Wireless

Official: <https://docs.espressif.com/projects/arduino-esp32/en/latest/api/wifi.html> and
<https://docs.espressif.com/projects/arduino-esp32/en/latest/api/espnow.html>

The radio is 2.4 GHz only. While Wi-Fi is on, ADC2 pins stop reading ([pins](pins.md)). Transmission draws current
peaks of several hundred mA ([storage-power](storage-power.md)).

## Wi-Fi station with reconnect, UDP

`secrets.h` defines `WIFI_SSID` and `WIFI_PASS`.

```cpp
#include <WiFi.h>
#include <WiFiUdp.h>
#include "secrets.h"

class CommandLink {
 public:
  explicit CommandLink(uint16_t port) : port_(port) {}

  void begin() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);                 // lower latency, more current
    WiFi.setAutoReconnect(true);
    connect();
  }
  void update() {
    if (WiFi.status() != WL_CONNECTED) {
      if (listening_) udp_.stop();
      listening_ = false;
      if (millis() - lastTryMs_ > 10000) {   // fallback when auto reconnect gives up
        WiFi.disconnect();
        connect();
      }
    } else if (!listening_) {
      listening_ = udp_.begin(port_);
    } else if (udp_.parsePacket() > 0) {
      handlePacket();
    }
  }
  bool stale() const { return !received_ || millis() - lastCommandMs_ > 500; }

 private:
  void connect() {
    WiFi.begin(WIFI_SSID, WIFI_PASS);     // returns at once
    lastTryMs_ = millis();
  }
  void handlePacket() {
    char buf[64];
    int n = udp_.read(buf, sizeof(buf) - 1);
    if (n <= 0) return;
    buf[n] = '\0';
    received_ = true;
    lastCommandMs_ = millis();
    udp_.beginPacket(udp_.remoteIP(), udp_.remotePort());
    udp_.print("ok");
    udp_.endPacket();
  }

  const uint16_t port_;
  WiFiUDP udp_;
  uint32_t lastTryMs_ = 0, lastCommandMs_ = 0;
  bool listening_ = false, received_ = false;
};

CommandLink commands(5005);

void setup() { commands.begin(); }

void loop() {
  commands.update();
  if (commands.stale()) { /* safe state */ }
}
```

Events, when polling is too slow: `WiFi.onEvent(fn, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);` with
`void fn(arduino_event_id_t event, arduino_event_info_t info)`. The reason is
`info.wifi_sta_disconnected.reason`.

Access point: `WiFi.softAP(ssid, password)` (password of 8 characters or more), address `192.168.4.1`.
Name on the network: `ESPmDNS`, `MDNS.begin("node")` gives `node.local`.

## UDP or TCP

| | UDP (`WiFiUDP`) | TCP (`WiFiClient`, `WiFiServer`) |
|---|---|---|
| suits | frequent commands and telemetry, newest wins | configuration, files, every byte matters |
| loss | silent: add a sequence number | retried, with delay |

```cpp
#include <WiFi.h>
#include "secrets.h"

class EchoServer {
 public:
  explicit EchoServer(uint16_t port) : server_(port) {}

  void begin() { server_.begin(); }
  void update() {
    if (!client_ || !client_.connected()) client_ = server_.accept();
    while (client_ && client_.available()) client_.write(client_.read());
  }

 private:
  WiFiServer server_;
  WiFiClient client_;
};

EchoServer echo(3333);

void setup() {
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  echo.begin();
}

void loop() { echo.update(); }
```

TCP is a byte stream: frame messages with a newline or a length. `client.connect(host, port, timeout_ms)` blocks, so
bound it and run it from a task. A vanished peer can look connected for minutes: use an application heartbeat.

## OTA

Needs an OTA partition scheme ([project-build](project-build.md)).

```cpp
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "secrets.h"             // also defines OTA_PASS

class OtaService {
 public:
  explicit OtaService(const char *hostname) : hostname_(hostname) {}

  void begin() {
    ArduinoOTA.setHostname(hostname_).setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() { /* stop actuators */ });
    ArduinoOTA.begin();
  }
  void update() { ArduinoOTA.handle(); }    // blocking work in loop() stalls an update

 private:
  const char *const hostname_;
};

OtaService ota("sensor-node");

void setup() {
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  ota.begin();
}

void loop() { ota.update(); }
```

A person uploads: `arduino-cli upload -p <ip> --upload-field password=<pw> .`, or in PlatformIO
`upload_protocol = espota` and `upload_port = <ip>`. Keep USB access, since a faulty image may lack working OTA.

## ESP-NOW

Direct frames between boards without a router. Up to 250 bytes in version 1.0 of the protocol (version 2.0 allows
1470 between peers that both have it). Both boards share one Wi-Fi channel: a station connected to a router uses
the router's channel.

```cpp
#include <WiFi.h>
#include <esp_now.h>

struct Msg {
  uint32_t seq;
  float value;
};

class NowPeer {
 public:
  explicit NowPeer(const uint8_t (&mac)[6]) { memcpy(mac_, mac, 6); }

  bool begin(esp_now_recv_cb_t onRecv) {
    inbox_ = xQueueCreate(4, sizeof(Msg));
    WiFi.mode(WIFI_STA);
    if (!inbox_ || esp_now_init() != ESP_OK) return false;
    esp_now_register_recv_cb(onRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac_, 6);
    peer.channel = 0;                          // current channel
    return esp_now_add_peer(&peer) == ESP_OK;
  }
  void accept(const uint8_t *data, int len) {  // runs in the Wi-Fi task
    if (len == sizeof(Msg)) xQueueSend(inbox_, data, 0);
  }
  bool receive(Msg &out) { return xQueueReceive(inbox_, &out, 0) == pdTRUE; }
  bool send(const Msg &m) { return esp_now_send(mac_, (const uint8_t *)&m, sizeof(m)) == ESP_OK; }

 private:
  uint8_t mac_[6];
  QueueHandle_t inbox_ = nullptr;
};

const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
NowPeer peer(BROADCAST);
bool ready = false;

// The C library fixes this shape. info->src_addr is the sender.
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { peer.accept(data, len); }
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {}   // delivery result

void setup() {
  Serial.begin(115200);
  ready = peer.begin(onRecv);
  if (ready) esp_now_register_send_cb(onSent);
}

void loop() {
  if (!ready) return;
  static uint32_t seq = 0, last = 0;
  Msg in;
  if (peer.receive(in)) Serial.println(in.seq);
  if (millis() - last >= 200) {
    last = millis();
    peer.send({++seq, 1.5f});
  }
}
```

| Core | Receive callback | Send callback |
|---|---|---|
| 3.3 | `(const esp_now_recv_info_t *, const uint8_t *, int)` | `(const wifi_tx_info_t *, esp_now_send_status_t)` |
| 3.0 to 3.2 | same as 3.3 | `(const uint8_t *mac, esp_now_send_status_t)` |
| 2.x | `(const uint8_t *mac, const uint8_t *, int)` | `(const uint8_t *mac, esp_now_send_status_t)` |

Read a board's MAC with `WiFi.macAddress()` after `WiFi.mode`. Core 3.x also offers the `ESP32_NOW.h` class wrapper.

## BLE, briefly

Use it for a phone or a low-rate nearby link. The core's `BLEDevice.h` library serves simple cases.
`NimBLE-Arduino` uses less flash and RAM. Their APIs differ, and core 4.0 reworks the Bluetooth libraries: start
from the examples of the installed version (offline in the core's `libraries/BLE/examples`). Classic serial
Bluetooth is `BluetoothSerial.h`, available on the original ESP32. Wi-Fi and Bluetooth share one radio, so
throughput drops when both run.
