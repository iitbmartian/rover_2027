/*
  Power box: one sketch, one file. Board: DOIT ESP32 DEVKIT V1, Arduino-ESP32 core 3.x.

  It does five things, each in its own section below:
    1. reads the current sensor (GPIO34) and the battery voltage (GPIO35) on the ADC
    2. reads the DHT11 temperature and humidity (GPIO4)
    3. listens to the Daly BMS over Bluetooth Low Energy (BLE)
    4. beeps two buzzers (GPIO25, GPIO26) at 1 Hz when the battery is low
    5. serves one text line a second over Wi-Fi (WebSocket) to whoever connects: the Raspberry Pi 5,
       a laptop, a browser

  Libraries to install first (Library Manager): "DHT sensor library" and "Adafruit Unified Sensor"
  by Adafruit, "WebSockets" by Markus Sattler (links2004), and "NimBLE-Arduino" by h2zero (2.x). NimBLE replaces the BLE library that
  ships with the core, which is too big to fit next to Wi-Fi in the default partition.

  The loop never calls delay(): everything runs on millis(), so the buzzers keep their beat
  whatever Wi-Fi or Bluetooth do. Scanning for and connecting to the BMS blocks for seconds, so it
  runs in its own FreeRTOS task. README.md has the wiring, the Bluetooth steps and the Wi-Fi steps.
*/

#include <DHT.h>
#include <NimBLEDevice.h>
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
// configs/health/power_box.yaml, with the same version and cell count as below.
static const IPAddress BOX_ADDRESS(192, 168, 69, 121);
static const IPAddress BOX_GATEWAY(192, 168, 69, 1);   // TO CONFIRM: the router's address
static const IPAddress BOX_NETMASK(255, 255, 255, 0);  // /24 until the network plan is agreed
static const uint16_t LINK_PORT = 80;
static const char * LINK_PATH = "/power_box";
static const uint8_t LINK_CLIENTS_MAX = 3;   // the Pi and two more (a laptop, a phone)
static const uint32_t LINK_PING_MS = 5000;   // a silent client is dropped after 3 missed pings
static const uint8_t PACKET_VERSION = 1;     // the number after "PB" in every line
static const uint8_t CELL_COUNT = 6;         // cells of the 6S Daly BMS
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

// The BMS over BLE: its module is named DL-xxxxxxxx and talks on service 0xFFF0.
static const char * BMS_NAME_PREFIX = "DL-";
static const uint16_t BMS_SERVICE = 0xFFF0;
static const uint16_t BMS_NOTIFY = 0xFFF1;       // BMS to ESP32
static const uint16_t BMS_WRITE = 0xFFF2;        // ESP32 to BMS
static const uint32_t BMS_SCAN_MS = 5000;
static const uint32_t BMS_RECONNECT_MS = 5000;   // wait after a failed connection
static const uint32_t BMS_REQUEST_GAP_MS = 200;  // between two requests of one round
static const uint32_t BMS_POLL_PERIOD_MS = 2000; // between two rounds
static const uint32_t BMS_TIMEOUT_MS = 10000;    // PLACEHOLDER: no frame this long means silent
static const uint8_t BMS_COMMANDS[] = {0x90, 0x92, 0x93, 0x94, 0x95};

// The buzzers.
static const float ALARM_VOLTS = 21.0f;          // beep when both voltages are under this
static const float ALARM_HYSTERESIS_V = 0.5f;    // PLACEHOLDER: above ALARM_VOLTS that ends it
static const uint32_t ALARM_DEBOUNCE_MS = 3000;  // PLACEHOLDER: under the limit before it starts
static const uint32_t BEEP_ON_MS = 100;          // 5 Hz: 0.1 s HIGH, 0.1 s LOW
static const uint32_t BEEP_OFF_MS = 100;
static const uint32_t SILENT_BEEP_ON_MS = 200;   // PLACEHOLDER: slower, when only GPIO35 can warn
static const uint32_t SILENT_BEEP_OFF_MS = 1800;
enum Alarm : uint8_t { ALARM_OFF = 0, ALARM_LOW_VOLTAGE = 1, ALARM_BMS_SILENT = 2 };

// ---------------------------------------------------------------- state
DHT dht(PIN_DHT, DHT11);

// What the ADC and the DHT11 gave last.
static float sensorVolts = NAN;   // current sensor output, V, after SENSOR_FACTOR
static float batteryVolts = NAN;  // battery, V, after BATTERY_FACTOR
static float boxTemperature = NAN; // degC
static float boxHumidity = NAN;    // %RH

// What the BMS said last. NaN, or -1 for a whole number, means not heard yet.
static float packVolts = NAN;      // V
static float packCurrent = NAN;    // A, positive while discharging
static float soc = NAN;            // percent
static float remainingAh = NAN;
static float tempMax = NAN;        // degC
static float tempMin = NAN;
static float cellVolts[CELL_COUNT];
static int cycles = -1;
static int chargeMos = -1;         // 1 on, 0 off
static int dischargeMos = -1;
static bool bmsHeard = false;
static uint32_t bmsLastMs = 0;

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

// ---------------------------------------------------------------- 3: the BMS
// A request is 13 bytes: A5 40 <command> 08, eight zeros and the sum of the first 12 bytes. A reply
// has the same shape with 01 in place of 40. Commands: 0x90 voltage, current, charge; 0x92
// temperatures; 0x93 MOSFETs and capacity; 0x94 cycles; 0x95 cell voltages, three a frame.

static const size_t FRAME = 13;
static QueueHandle_t notifications;  // chunks of bytes from the BLE callback to loop()

struct Chunk {
  uint8_t length;
  uint8_t bytes[20];
};

static uint8_t sum12(const uint8_t * frame)
{
  uint8_t sum = 0;
  for (size_t i = 0; i < FRAME - 1; i++) {
    sum += frame[i];
  }
  return sum;
}

static uint16_t word(const uint8_t * d)
{
  return (d[0] << 8) | d[1];
}

// One good reply frame: keep what it says. d points at the 8 data bytes.
static void keepFrame(uint8_t command, const uint8_t * d)
{
  switch (command) {
    case 0x90:
      packVolts = word(d) / 10.0f;
      packCurrent = (30000 - (int)word(d + 4)) / 10.0f;  // the BMS sends (raw - 30000) x 0.1 A, negative
                                                          // while discharging; the Pi wants the opposite
      soc = word(d + 6) / 10.0f;
      break;
    case 0x92:
      tempMax = (int)d[0] - 40;
      tempMin = (int)d[2] - 40;
      break;
    case 0x93:
      chargeMos = d[1] ? 1 : 0;
      dischargeMos = d[2] ? 1 : 0;
      remainingAh = (((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | (d[6] << 8) | d[7]) / 1000.0f;
      break;
    case 0x94:
      cycles = word(d + 5);
      break;
    case 0x95:
      for (int i = 0; i < 3; i++) {  // three cells a frame, the frame number starts at 1
        const int cell = (d[0] - 1) * 3 + i;
        if (cell >= 0 && cell < CELL_COUNT) {
          cellVolts[cell] = word(d + 1 + 2 * i) / 1000.0f;
        }
      }
      break;
    default:
      break;
  }
}

// Bytes arrive split, joined or with junk. A frame is taken when it lines up and its sum is right;
// anything else is dropped one byte at a time.
static void takeBytes(const uint8_t * data, size_t length, uint32_t now)
{
  static uint8_t buffer[2 * FRAME];
  static size_t held = 0;
  for (size_t i = 0; i < length; i++) {
    buffer[held++] = data[i];
    while (held >= FRAME) {
      const bool good = buffer[0] == 0xA5 && buffer[1] == 0x01 && buffer[3] == 0x08 &&
        sum12(buffer) == buffer[12];
      if (good) {
        keepFrame(buffer[2], buffer + 4);
        bmsHeard = true;
        bmsLastMs = now;
      }
      const size_t used = good ? FRAME : 1;
      memmove(buffer, buffer + used, held - used);
      held -= used;
    }
  }
}

static bool bmsAlive(uint32_t now)
{
  return bmsHeard && now - bmsLastMs <= BMS_TIMEOUT_MS;
}

static void onNotify(NimBLERemoteCharacteristic *, uint8_t * data, size_t length, bool)
{
  Chunk chunk;
  for (size_t at = 0; at < length; at += sizeof(chunk.bytes)) {
    chunk.length = min(length - at, sizeof(chunk.bytes));
    memcpy(chunk.bytes, data + at, chunk.length);
    xQueueSend(notifications, &chunk, 0);  // a full queue drops bytes; the stream resyncs itself
  }
}

// Drop the client of an earlier try. A fresh one is made for every try, so the scan callback of
// NimBLE, which looks through its client list, never meets one left over from a failed connect.
static void dropClient(NimBLEClient *& client, NimBLERemoteCharacteristic *& writer)
{
  if (client != nullptr) {
    NimBLEDevice::deleteClient(client);
    client = nullptr;
  }
  writer = nullptr;
}

// Find the module by its name, connect, and subscribe. False means try again later.
static bool connectToBms(NimBLEClient *& client, NimBLERemoteCharacteristic *& writer)
{
  dropClient(client, writer);
  NimBLEScan * scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults found = scan->getResults(BMS_SCAN_MS, false);
  const NimBLEAdvertisedDevice * bms = nullptr;
  for (int i = 0; i < found.getCount() && bms == nullptr; i++) {
    const NimBLEAdvertisedDevice * device = found.getDevice(i);
    if (device->getName().rfind(BMS_NAME_PREFIX, 0) == 0) {
      bms = device;  // not heard at all: is the phone app still connected to it?
    }
  }
  if (bms == nullptr) {
    return false;
  }
  client = NimBLEDevice::createClient();
  if (client == nullptr || !client->connect(bms)) {
    dropClient(client, writer);
    return false;
  }
  NimBLERemoteService * service = client->getService(NimBLEUUID(BMS_SERVICE));
  NimBLERemoteCharacteristic * notify = service ? service->getCharacteristic(NimBLEUUID(BMS_NOTIFY)) : nullptr;
  writer = service ? service->getCharacteristic(NimBLEUUID(BMS_WRITE)) : nullptr;
  if (notify == nullptr || writer == nullptr || !notify->canNotify() || !notify->subscribe(true, onNotify)) {
    dropClient(client, writer);  // the UUIDs are not those of this module: check them with a BLE scanner app
    return false;
  }
  return true;
}

// Own task: connects when the link is down, and sends the five requests of a round every
// BMS_POLL_PERIOD_MS, BMS_REQUEST_GAP_MS apart. vTaskDelay only gives the processor back to the
// other tasks; the Arduino loop() is not held up by it.
static void bleTask(void *)
{
  NimBLEDevice::init("");
  NimBLEClient * client = nullptr;
  NimBLERemoteCharacteristic * writer = nullptr;
  uint32_t retryAt = 0, roundStart = 0;
  size_t next = sizeof(BMS_COMMANDS);  // the round is over until the next one starts
  for (;;) {
    const uint32_t now = millis();
    if (client == nullptr || !client->isConnected()) {
      if (now >= retryAt) {
        if (connectToBms(client, writer)) {
          next = sizeof(BMS_COMMANDS);  // the old round is over: no requests back to back
          roundStart = millis();
        } else {
          retryAt = millis() + BMS_RECONNECT_MS;
        }
      }
    } else {
      if (next == sizeof(BMS_COMMANDS) && now - roundStart >= BMS_POLL_PERIOD_MS) {
        roundStart = now;
        next = 0;
      }
      if (next < sizeof(BMS_COMMANDS) && now - roundStart >= next * BMS_REQUEST_GAP_MS) {
        uint8_t request[FRAME] = {0xA5, 0x40, BMS_COMMANDS[next++], 0x08};
        request[12] = sum12(request);
        writer->writeValue(request, FRAME, false);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------------------------------------------------------- 4: the buzzers
// Both under ALARM_VOLTS (the BMS pack voltage and GPIO35 after its factor) beeps at 1 Hz. If the BMS
// is silent only GPIO35 can warn, so it beeps in the slower pattern, to tell the two apart. The
// debounce and the hysteresis keep a dip or noise at the limit from starting and stopping it.

static bool under(float volts, float limit)
{
  return !isnan(volts) && volts < limit;
}

static void updateBuzzers(uint32_t now)
{
  static uint32_t startedMs = 0, pendingMs = 0;
  static bool pending = false;
  const bool alive = bmsAlive(now);
  const float limit = ALARM_VOLTS + (alarmState != ALARM_OFF ? ALARM_HYSTERESIS_V : 0.0f);
  // both must agree while the BMS answers; without its pack voltage the battery pin decides alone
  const bool packKnown = alive && !isnan(packVolts);
  const bool low = under(batteryVolts, limit) && (!packKnown || under(packVolts, limit));
  const uint8_t wanted = !low ? ALARM_OFF : (alive ? ALARM_LOW_VOLTAGE : ALARM_BMS_SILENT);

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
    } else if (alarmState != wanted) {  // the pattern changes and starts over
      alarmState = wanted;
      startedMs = now;
    }
    if (alarmState != ALARM_OFF) {
      const bool silent = alarmState == ALARM_BMS_SILENT;
      const uint32_t on = silent ? SILENT_BEEP_ON_MS : BEEP_ON_MS;
      const uint32_t off = silent ? SILENT_BEEP_OFF_MS : BEEP_OFF_MS;
      buzzerOn = (now - startedMs) % (on + off) < on;
    }
  }
  digitalWrite(PIN_BUZZER_A, buzzerOn ? HIGH : LOW);
  digitalWrite(PIN_BUZZER_B, buzzerOn ? HIGH : LOW);
}

// ---------------------------------------------------------------- 5: Wi-Fi and the packet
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
  const float bmsAge = bmsHeard ? (now - bmsLastMs) / 1000.0f : -1.0f;

  char line[220];
  int length = snprintf(line, sizeof(line),
      "PB%u,%lu,%lu,%d,%d,%.1f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%d,%d,%d,%.1f,%.1f,"
      "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f",
      PACKET_VERSION, (unsigned long)sequence++, (unsigned long)(now / 1000),
      connected ? WiFi.RSSI() : 0, alarmState, bmsAge, known(sensorVolts), known(batteryVolts),
      known(boxTemperature), known(boxHumidity), known(packVolts), known(packCurrent), known(soc),
      known(remainingAh), cycles, chargeMos, dischargeMos, known(tempMax), known(tempMin),
      known(cellVolts[0]), known(cellVolts[1]), known(cellVolts[2]), known(cellVolts[3]),
      known(cellVolts[4]), known(cellVolts[5]));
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
  for (int i = 0; i < CELL_COUNT; i++) {
    cellVolts[i] = NAN;
  }
  WiFi.mode(WIFI_STA);
  WiFi.config(BOX_ADDRESS, BOX_GATEWAY, BOX_NETMASK);  // fixed address, no DHCP
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  notifications = xQueueCreate(16, sizeof(Chunk));
  boxLink.start();
  xTaskCreatePinnedToCore(bleTask, "ble", 6144, nullptr, 1, nullptr, 0);
}

void loop()
{
  const uint32_t now = millis();
  readSensors(now);
  Chunk chunk;
  while (xQueueReceive(notifications, &chunk, 0) == pdTRUE) {
    takeBytes(chunk.bytes, chunk.length, now);
  }
  updateBuzzers(now);
  boxLink.loop();
  sendPacket(now);
  keepWifi(now);
}
