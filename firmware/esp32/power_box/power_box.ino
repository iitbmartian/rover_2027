/*
  Power box: one sketch, one file. Board: DOIT ESP32 DEVKIT V1, Arduino-ESP32 core 3.x.

  It does four things, each in its own section below:
    1. reads the current sensor (GPIO34) and the battery voltage (GPIO35) on the ADC
    2. reads the DHT11 temperature and humidity (GPIO4)
    3. beeps two buzzers (GPIO25, GPIO26) at 5 Hz when the battery is low
    4. serves one text line a second over Wi-Fi (WebSocket) to whoever connects: the Raspberry Pi 5,
       a laptop, a browser

  Libraries to install first (Library Manager): "DHT sensor library" and "Adafruit Unified Sensor"
  by Adafruit, and "WebSockets" by Markus Sattler (links2004). There is no Bluetooth.

  The loop never calls delay(): everything runs on millis(), so the buzzers keep their beat
  whatever Wi-Fi does. README.md has the wiring and the Wi-Fi steps.
*/

#include <DHT.h>
#include <WiFi.h>

// Do not define WEBSOCKETS_SERVER_CLIENT_MAX here: the library is built without it, and a different
// value in this file makes the two disagree on the size of the server and overwrite other memory.
#include <WebSocketsServer.h>

// ===== EDIT THESE ON YOUR OWN COMPUTER AND NEVER COMMIT THEM =====
// The rover's network.
static const char * WIFI_SSID = "CHANGE_ME";
static const char * WIFI_PASSWORD = "CHANGE_ME";
// ==================================================================

// ---------------------------------------------------------------- settings
// The box has a fixed address: reserve the same one in the router. The Pi reads it as `url` in
// configs/health/power_box.yaml, with the same version as below.
static const IPAddress BOX_ADDRESS(192, 168, 69, 121);
static const IPAddress BOX_GATEWAY(192, 168, 69, 1);   // TO CONFIRM: the router's address
static const IPAddress BOX_NETMASK(255, 255, 255, 0);  // /24 until the network plan is agreed
static const uint16_t LINK_PORT = 80;
static const char * LINK_PATH = "/power_box";
static const uint8_t LINK_CLIENTS_MAX = 3;   // the Pi and two more (a laptop, a phone)
static const uint32_t LINK_PING_MS = 5000;   // a silent client is dropped after 3 missed pings
static const uint8_t PACKET_VERSION = 2;     // the number after "PB" in every line
static const uint32_t SEND_PERIOD_MS = 1000; // one packet a second
static const uint32_t WIFI_RETRY_MS = 30000; // down this long before a fresh join; over join and DHCP time

// Pins (connector pin in brackets).
static const uint8_t PIN_CURRENT_SENSOR = 34; // [J2_5] current sensor voltage, ADC1, input only
static const uint8_t PIN_BATTERY = 35;        // [J2_6] battery voltage behind a divider, ADC1
static const uint8_t PIN_DHT = 4;             // [J3_13] DHT11 data
static const uint8_t PIN_BUZZER_A = 25;
static const uint8_t PIN_BUZZER_B = 26;

// Readings.
static const float SENSOR_FACTOR = 2.5f / 1.65f; // the PCB buffer scales 5 V down to 3.3 V
static const float BATTERY_FACTOR = 11.0f;       // the PCB divider
static const uint32_t ADC_PERIOD_MS = 100;       // between two ADC reads
static const uint32_t DHT_PERIOD_MS = 2000;      // between two DHT11 reads; the part needs over 1 s

// The buzzers.
static const float ALARM_VOLTS = 21.0f;          // beep when the battery voltage is under this
static const float ALARM_HYSTERESIS_V = 0.5f;    // PLACEHOLDER: above ALARM_VOLTS that ends it
static const uint32_t ALARM_DEBOUNCE_MS = 3000;  // PLACEHOLDER: under the limit before it starts
static const uint32_t BEEP_ON_MS = 100;          // 5 Hz: 0.1 s HIGH, 0.1 s LOW
static const uint32_t BEEP_OFF_MS = 100;
enum Alarm : uint8_t { ALARM_OFF = 0, ALARM_LOW_VOLTAGE = 1 };

// ---------------------------------------------------------------- state
DHT dht(PIN_DHT, DHT11);

// What the ADC and the DHT11 gave last.
static float sensorVolts = NAN;   // current sensor output, V, after SENSOR_FACTOR
static float batteryVolts = NAN;  // battery, V, after BATTERY_FACTOR
static float boxTemperature = NAN; // degC
static float boxHumidity = NAN;    // %RH

static uint8_t alarmState = ALARM_OFF;
static bool buzzerOn = false;

// ---------------------------------------------------------------- 1 and 2: ADC and DHT11
// The ADC pins read up to about 3.1 V with 11 dB attenuation. analogReadMilliVolts() applies the
// chip's own calibration.

static void readSensors(uint32_t now)
{
  static uint32_t lastAdc = 0, lastDht = 0;
  if (now - lastAdc >= ADC_PERIOD_MS) {
    lastAdc = now;
    sensorVolts = analogReadMilliVolts(PIN_CURRENT_SENSOR) / 1000.0f * SENSOR_FACTOR;
    batteryVolts = analogReadMilliVolts(PIN_BATTERY) / 1000.0f * BATTERY_FACTOR;
  }
  if (now - lastDht >= DHT_PERIOD_MS) {
    lastDht = now;
    boxTemperature = dht.readTemperature();  // NaN when the read failed
    boxHumidity = dht.readHumidity();
  }
}

// ---------------------------------------------------------------- 3: the buzzers
// A battery voltage under ALARM_VOLTS beeps at 5 Hz. The debounce and the hysteresis keep a dip or
// noise at the limit from starting and stopping it. The decision uses only GPIO35, so it works with
// Wi-Fi off.

static bool under(float volts, float limit)
{
  return !isnan(volts) && volts < limit;
}

static void updateBuzzers(uint32_t now)
{
  static uint32_t startedMs = 0, pendingMs = 0;
  static bool pending = false;
  const float limit = ALARM_VOLTS + (alarmState != ALARM_OFF ? ALARM_HYSTERESIS_V : 0.0f);
  const uint8_t wanted = under(batteryVolts, limit) ? ALARM_LOW_VOLTAGE : ALARM_OFF;

  if (wanted == ALARM_OFF) {
    pending = false;
    alarmState = ALARM_OFF;
    buzzerOn = false;
  } else {
    if (alarmState == ALARM_OFF) {  // a new dip: wait out the debounce
      if (!pending) {
        pending = true;
        pendingMs = now;
      }
      if (now - pendingMs >= ALARM_DEBOUNCE_MS) {
        pending = false;
        alarmState = wanted;
        startedMs = now;
      }
    }
    if (alarmState != ALARM_OFF) {
      buzzerOn = (now - startedMs) % (BEEP_ON_MS + BEEP_OFF_MS) < BEEP_ON_MS;
    }
  }
  digitalWrite(PIN_BUZZER_A, buzzerOn ? HIGH : LOW);
  digitalWrite(PIN_BUZZER_B, buzzerOn ? HIGH : LOW);
}

// ---------------------------------------------------------------- 4: Wi-Fi and the packet
// One text line: PB<version>,<fields>*<checksum>. The checksum is the XOR of every character before
// the star, in two hex digits. A value not known is "nan". The field order, and the scale of each
// field, are those of configs/health/power_box.yaml and docs/hardware/power_box_packet.md.

static float known(float value)
{
  return isnan(value) ? NAN : value;  // one spelling of not-a-number: "nan"
}

// The transport: a WebSocket server on LINK_PATH, read only. send() puts one line on every client
// and never waits for one; with none connected it does nothing. A plain browser request for "/"
// gets a small page that opens the same link and prints the lines.
class BoxLink : public WebSocketsServer {
 public:
  BoxLink() : WebSocketsServer(LINK_PORT) {}

  void start()
  {
    begin();
    onEvent([this](uint8_t num, WStype_t type, uint8_t * payload, size_t) {
      if (type == WStype_CONNECTED &&
          (strcmp((const char *)payload, LINK_PATH) != 0 || connectedClients() > LINK_CLIENTS_MAX)) {
        disconnect(num);  // only LINK_PATH is served, and to LINK_CLIENTS_MAX clients
      }                   // text a client sends is ignored: the box takes no commands
    });
    enableHeartbeat(LINK_PING_MS, LINK_PING_MS, 3);
  }

  void send(const char * line, size_t length)
  {
    if (connectedClients() > 0) {
      broadcastTXT(line, length);
    }
  }

 protected:
  void handleNonWebsocketConnection(WSclient_t * client) override
  {
    static const char PAGE[] =
        "<!doctype html><title>power box</title><pre id=o>waiting</pre><script>"
        "new WebSocket('ws://'+location.host+'/power_box').onmessage=e=>o.textContent=e.data"
        "</script>";
    char head[96];
    snprintf(head, sizeof(head),
        "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
        (unsigned)(sizeof(PAGE) - 1));
    client->tcp->write(head);
    client->tcp->write(PAGE);
    clientDisconnect(client);
  }
};

BoxLink boxLink;

static void sendPacket(uint32_t now)
{
  static uint32_t lastMs = 0, sequence = 0;
  if (now - lastMs < SEND_PERIOD_MS) {
    return;
  }
  lastMs = now;
  const bool connected = WiFi.status() == WL_CONNECTED;

  char line[220];
  int length = snprintf(line, sizeof(line),
      "PB%u,%lu,%lu,%d,%d,%.3f,%.3f,%.1f,%.1f",
      PACKET_VERSION, (unsigned long)sequence++, (unsigned long)(now / 1000),
      connected ? WiFi.RSSI() : 0, alarmState, known(sensorVolts), known(batteryVolts),
      known(boxTemperature), known(boxHumidity));
  uint8_t xorSum = 0;
  for (int i = 0; i < length; i++) {
    xorSum ^= (uint8_t)line[i];
  }
  length += snprintf(line + length, sizeof(line) - length, "*%02X", xorSum);

  if (connected) {  // not joined: the line is dropped, and its sequence number shows the gap
    boxLink.send(line, length);
  }
}

// The core reconnects by itself (setAutoReconnect). This is the fallback: a fresh begin when the link
// has stayed down for WIFI_RETRY_MS, longer than joining and DHCP take, so a try under way is never
// cut off.
static void keepWifi(uint32_t now)
{
  static uint32_t lastTry = 0;
  if (WiFi.status() == WL_CONNECTED) {
    lastTry = now;
  } else if (now - lastTry >= WIFI_RETRY_MS) {
    lastTry = now;
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// ---------------------------------------------------------------- Arduino

void setup()
{
  pinMode(PIN_BUZZER_A, OUTPUT);
  pinMode(PIN_BUZZER_B, OUTPUT);
  digitalWrite(PIN_BUZZER_A, LOW);
  digitalWrite(PIN_BUZZER_B, LOW);
  analogSetPinAttenuation(PIN_CURRENT_SENSOR, ADC_11db);
  analogSetPinAttenuation(PIN_BATTERY, ADC_11db);
  dht.begin();
  WiFi.mode(WIFI_STA);
  WiFi.config(BOX_ADDRESS, BOX_GATEWAY, BOX_NETMASK);  // fixed address, no DHCP
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  boxLink.start();
}

void loop()
{
  const uint32_t now = millis();
  readSensors(now);
  updateBuzzers(now);
  boxLink.loop();
  sendPacket(now);
  keepWifi(now);
}
