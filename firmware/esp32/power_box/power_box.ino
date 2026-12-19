/*
  The power box: reads the battery voltage, a current sensor and a DHT11, listens to the Daly BMS
  over BLE, sounds two buzzers on a low battery, and sends one text line a second to the Pi over
  Wi-Fi (UDP). It takes no commands.

  Board: DOIT ESP32 DEVKIT V1, Arduino-ESP32 core 3.x (core 4 no longer ships the BLE library).
  Libraries: "DHT sensor library" and "Adafruit Unified Sensor".
  Build: arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 \
           --build-property build.partitions=huge_app --build-property upload.maximum_size=3145728 .
  (the Huge APP partition: Wi-Fi and BLE do not fit the default 1.2 MB)

  Line to the Pi: PB<version>,<sequence>,<uptime s>,<wifi dBm>,<buzzer alarm>,<bms age s>,
  <sensor V>,<battery V>,<box degC>,<box %RH>,<pack V>,<pack A>,<soc %>,<remaining Ah>,<cycles>,
  <charge mos>,<discharge mos>,<temp max>,<temp min>,<cell 1..6 V>*<xor of the text, 2 hex digits>
  A value not known is "nan", or -1 for a whole number. Field order and scales are those of
  configs/health/power_box.yaml and docs/hardware/power_box_packet.md; change them together.

  The loop never calls delay(), so the buzzers keep their beat whatever Wi-Fi or BLE do. BLE
  connecting blocks, so it runs in its own task.
*/

#include <BLEDevice.h>
#include <DHT.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ===== EDIT THESE ON YOUR OWN COMPUTER AND NEVER COMMIT THEM =====
// The network of the rover and the address of the Raspberry Pi on it. PLACEHOLDERS.
static const char * WIFI_SSID = "CHANGE_ME";
static const char * WIFI_PASSWORD = "CHANGE_ME";
static const char * PI_ADDRESS = "192.168.0.50";
// ==================================================================

// ---- the link to the Pi (configs/health/power_box.yaml holds the same port, version and cells)
#define UDP_PORT 4210               // PLACEHOLDER: confirm with the Pi's setup
#define PACKET_VERSION 1            // the number after "PB" in every line
#define CELL_COUNT 6                // cells of the 6S Daly BMS
#define SEND_PERIOD_MS 1000         // one packet a second
#define WIFI_RETRY_MS 30000         // ms down before a fresh join; over join and DHCP time

// ---- pins of the DOIT ESP32 DEVKIT V1
#define PIN_CURRENT_SENSOR 34       // [J2_5] current sensor voltage, ADC1, input only
#define PIN_BATTERY_VOLTS 35        // [J2_6] battery voltage behind a divider, ADC1, input only
#define PIN_DHT 4                   // [J3_13] DHT11 data
#define PIN_BUZZER_A 25
#define PIN_BUZZER_B 26

// ---- readings
#define SENSOR_FACTOR 1.5151515     // sensor volts = pin volts x 2.5 / 1.65
#define BATTERY_FACTOR 11.0         // battery volts = pin volts x 11, the divider
#define ADC_PERIOD_MS 100           // ms between two reads of the two ADC pins
#define DHT_PERIOD_MS 2000          // ms between two DHT11 reads; the part needs over 1 s

// ---- the BMS over BLE
#define BMS_NAME_PREFIX "DL-"       // the module is named DL-xxxxxxxx
#define BMS_REQUEST_GAP_MS 200      // ms between two requests of one round
#define BMS_POLL_PERIOD_MS 2000     // ms between two rounds
#define BMS_SCAN_SECONDS 5          // seconds of one scan
#define BMS_RECONNECT_MS 5000       // ms to wait after a failed connection
#define BMS_TIMEOUT_MS 10000        // PLACEHOLDER: no frame for this long means the BMS is silent

// ---- the buzzers
#define ALARM_VOLTS 21.0            // V, beep when the pack is under this
#define ALARM_HYSTERESIS_V 0.5      // PLACEHOLDER: V above ALARM_VOLTS that ends the alarm
#define ALARM_DEBOUNCE_MS 3000      // PLACEHOLDER: ms under the limit before the alarm starts
#define BEEP_ON_MS 500              // 1 Hz beep: 0.5 s on
#define BEEP_OFF_MS 500             // 0.5 s off
#define SILENT_BEEP_ON_MS 200       // PLACEHOLDER: slower pattern, only the battery pin can warn
#define SILENT_BEEP_OFF_MS 1800     // PLACEHOLDER

static BLEUUID SERVICE_UUID((uint16_t)0xFFF0);
static BLEUUID NOTIFY_UUID((uint16_t)0xFFF1);  // BMS to ESP32
static BLEUUID WRITE_UUID((uint16_t)0xFFF2);   // ESP32 to BMS

// ------------------------------------------------------------------ Daly BMS frames

static const size_t FRAME_LENGTH = 13;
static const uint8_t COMMANDS[] = {0x90, 0x92, 0x93, 0x94, 0x95};
static const size_t COMMAND_COUNT = sizeof(COMMANDS);

// What the BMS has said so far, in physical units. Not heard yet: NaN, or -1 for a count.
struct Bms
{
  float packVolts = NAN;
  float packAmps = NAN;  // positive while discharging (the BMS sends it the other way)
  float soc = NAN;       // percent
  float remainingAh = NAN;
  int cycles = -1;
  int chargeMos = -1;  // 1 on, 0 off
  int dischargeMos = -1;
  float tempMax = NAN;
  float tempMin = NAN;
  float cells[CELL_COUNT] = {NAN, NAN, NAN, NAN, NAN, NAN};
};

static Bms bms;
static uint8_t frame[2 * FRAME_LENGTH];
static size_t frameLength = 0;
static bool bmsHeard = false;
static uint32_t bmsLastMs = 0;
static uint32_t pollRoundMs = 0;
static size_t pollNext = 0;

static uint8_t frameSum(const uint8_t * f)
{
  uint8_t sum = 0;
  for (size_t i = 0; i < FRAME_LENGTH - 1; i++) {
    sum += f[i];
  }
  return sum;
}

static uint16_t word(const uint8_t * d)
{
  return (uint16_t)((d[0] << 8) | d[1]);
}

static void buildRequest(uint8_t cmd, uint8_t * out)
{
  memset(out, 0, FRAME_LENGTH);
  out[0] = 0xA5;
  out[1] = 0x40;
  out[2] = cmd;
  out[3] = 0x08;
  out[12] = frameSum(out);
}

static void readFrame(uint8_t cmd, const uint8_t * d)
{
  switch (cmd) {
    case 0x90:
      bms.packVolts = word(d) / 10.0f;
      bms.packAmps = (30000 - (int)word(d + 4)) / 10.0f;  // the BMS sends (raw - 30000) x 0.1 A
      bms.soc = word(d + 6) / 10.0f;
      break;
    case 0x92:
      bms.tempMax = (float)((int)d[0] - 40);
      bms.tempMin = (float)((int)d[2] - 40);
      break;
    case 0x93:
      bms.chargeMos = d[1] ? 1 : 0;
      bms.dischargeMos = d[2] ? 1 : 0;
      bms.remainingAh = (float)(((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) |
                                ((uint32_t)d[6] << 8) | (uint32_t)d[7]) / 1000.0f;
      break;
    case 0x94:
      bms.cycles = word(d + 5);
      break;
    case 0x95: {  // three cells a frame, the frame number starts at 1
      const int base = ((int)d[0] - 1) * 3;
      for (int i = 0; i < 3; i++) {
        const int cell = base + i;
        if (cell >= 0 && cell < CELL_COUNT) {
          bms.cells[cell] = word(d + 1 + 2 * i) / 1000.0f;
        }
      }
      break;
    }
    default:  // a good frame of a command the packet has no field for
      break;
  }
}

// Bytes as the BLE notification gives them: split, joined or with junk. Whole good frames update
// bms; anything else is dropped one byte at a time until a frame lines up.
static void pushBytes(const uint8_t * data, size_t length, uint32_t now)
{
  for (size_t i = 0; i < length; i++) {
    frame[frameLength++] = data[i];
    while (frameLength >= FRAME_LENGTH) {
      if (frame[0] == 0xA5 && frame[1] == 0x01 && frame[3] == 0x08 &&
          frameSum(frame) == frame[12]) {
        readFrame(frame[2], frame + 4);
        bmsHeard = true;
        bmsLastMs = now;
        memmove(frame, frame + FRAME_LENGTH, frameLength - FRAME_LENGTH);
        frameLength -= FRAME_LENGTH;
      } else {
        memmove(frame, frame + 1, frameLength - 1);
        frameLength--;
      }
    }
  }
}

static bool bmsAlive(uint32_t now)
{
  return bmsHeard && (uint32_t)(now - bmsLastMs) <= BMS_TIMEOUT_MS;
}

// True and the command when a request is due: one round every BMS_POLL_PERIOD_MS, the requests
// BMS_REQUEST_GAP_MS apart.
static bool requestDue(uint32_t now, uint8_t * cmd)
{
  if (pollNext == COMMAND_COUNT) {
    if ((uint32_t)(now - pollRoundMs) < BMS_POLL_PERIOD_MS) {
      return false;
    }
    pollRoundMs = now;
    pollNext = 0;
  }
  if ((uint32_t)(now - pollRoundMs) < pollNext * (uint32_t)BMS_REQUEST_GAP_MS) {
    return false;
  }
  *cmd = COMMANDS[pollNext++];
  return true;
}

// ------------------------------------------------------------------ buzzer

enum Alarm : uint8_t { ALARM_OFF = 0, ALARM_UNDER_VOLTAGE = 1, ALARM_BMS_SILENT = 2 };

static uint8_t activeAlarm = ALARM_OFF;
static bool buzzerOn = false;
static bool alarmPending = false;  // under the limit, not for long enough yet
static uint32_t pendingMs = 0;     // when it went under
static uint32_t alarmStartMs = 0;  // when the alarm, or its pattern, began

static bool isLow(float volts, float limit)
{
  return !isnan(volts) && volts < limit;
}

// batteryVolts: the pin reading times BATTERY_FACTOR, NaN when not read.
static void updateBuzzer(uint32_t now, float batteryVolts)
{
  const bool alive = bmsAlive(now);
  // an alarm that is on ends only above the limit plus the hysteresis
  const float limit = ALARM_VOLTS + (activeAlarm != ALARM_OFF ? ALARM_HYSTERESIS_V : 0.0f);
  const bool batteryLow = isLow(batteryVolts, limit);
  // both must agree while the BMS answers; without its pack voltage the battery pin decides alone
  const bool packKnown = alive && !isnan(bms.packVolts);
  const bool wantedLow = packKnown ? (batteryLow && isLow(bms.packVolts, limit)) : batteryLow;
  const uint8_t wanted = !wantedLow ? ALARM_OFF : (alive ? ALARM_UNDER_VOLTAGE : ALARM_BMS_SILENT);

  if (wanted == ALARM_OFF) {
    alarmPending = false;
    activeAlarm = ALARM_OFF;
    buzzerOn = false;
    return;
  }
  if (activeAlarm == ALARM_OFF) {  // a new dip: wait out the debounce
    if (!alarmPending) {
      alarmPending = true;
      pendingMs = now;
    }
    if ((uint32_t)(now - pendingMs) < ALARM_DEBOUNCE_MS) {
      return;
    }
    alarmPending = false;
    activeAlarm = wanted;
    alarmStartMs = now;
  } else if (activeAlarm != wanted) {  // the pattern changes, and starts over
    activeAlarm = wanted;
    alarmStartMs = now;
  }
  const bool silent = activeAlarm == ALARM_BMS_SILENT;
  const uint32_t onMs = silent ? SILENT_BEEP_ON_MS : BEEP_ON_MS;
  const uint32_t offMs = silent ? SILENT_BEEP_OFF_MS : BEEP_OFF_MS;
  buzzerOn = (uint32_t)(now - alarmStartMs) % (onMs + offMs) < onMs;
}

// ------------------------------------------------------------------ the line to the Pi

static char packet[320];  // the line is about 160 bytes
static size_t packetLength = 0;

static void addText(const char * text)
{
  const size_t room = sizeof(packet) - 1 - packetLength;
  const size_t n = strlen(text);
  const size_t take = n < room ? n : room;
  memcpy(packet + packetLength, text, take);
  packetLength += take;
}

static void addFloat(float value, int decimals)
{
  char digits[24];
  if (isnan(value) || isinf(value)) {
    strcpy(digits, ",nan");
  } else {
    snprintf(digits, sizeof(digits), ",%.*f", decimals, (double)value);
  }
  addText(digits);
}

static void addWhole(long value)
{
  char digits[16];
  snprintf(digits, sizeof(digits), ",%ld", value);
  addText(digits);
}

static uint32_t sequence = 0;
static int wifiRssi = 0;
static float temperature = NAN;
static float humidity = NAN;
static float sensorPinMv = NAN;
static float batteryPinMv = NAN;

static void buildPacket(uint32_t now)
{
  packetLength = 0;
  char head[8];
  snprintf(head, sizeof(head), "PB%d", PACKET_VERSION);
  addText(head);
  addWhole((long)sequence++);
  addWhole((long)(now / 1000));
  addWhole(wifiRssi);
  addWhole(activeAlarm);
  addFloat(bmsHeard ? (float)(uint32_t)(now - bmsLastMs) / 1000.0f : -1.0f, 1);
  addFloat(sensorPinMv / 1000.0f * (float)SENSOR_FACTOR, 3);
  addFloat(batteryPinMv / 1000.0f * (float)BATTERY_FACTOR, 3);
  addFloat(temperature, 1);
  addFloat(humidity, 1);
  addFloat(bms.packVolts, 1);
  addFloat(bms.packAmps, 1);
  addFloat(bms.soc, 1);
  addFloat(bms.remainingAh, 3);
  addWhole(bms.cycles);
  addWhole(bms.chargeMos);
  addWhole(bms.dischargeMos);
  addFloat(bms.tempMax, 1);
  addFloat(bms.tempMin, 1);
  for (int i = 0; i < CELL_COUNT; i++) {
    addFloat(bms.cells[i], 3);
  }
  uint8_t sum = 0;
  for (size_t i = 0; i < packetLength; i++) {
    sum ^= (uint8_t)packet[i];
  }
  char tail[8];
  snprintf(tail, sizeof(tail), "*%02X", (unsigned)sum);
  addText(tail);
  packet[packetLength] = 0;
}

// ------------------------------------------------------------------ BLE, in its own task

struct Chunk
{
  uint8_t length;
  uint8_t bytes[64];
};

static DHT dht(PIN_DHT, DHT11);
static WiFiUDP udp;
static IPAddress piAddress;
static QueueHandle_t notifications;  // Chunk: from the BLE callback to loop()
static QueueHandle_t requests;       // Chunk: from loop() to the BLE task
static BLEAdvertisedDevice * bmsDevice = nullptr;
static BLEClient * bmsClient = nullptr;
static BLERemoteCharacteristic * writeCharacteristic = nullptr;

static void onNotify(BLERemoteCharacteristic *, uint8_t * data, size_t length, bool)
{
  for (size_t at = 0; at < length; at += sizeof(Chunk::bytes)) {
    Chunk chunk;
    chunk.length = min(length - at, sizeof(chunk.bytes));
    memcpy(chunk.bytes, data + at, chunk.length);
    xQueueSend(notifications, &chunk, 0);  // a full queue drops the bytes; the stream resyncs
  }
}

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks
{
  void onResult(BLEAdvertisedDevice device)
  {
    String name = device.getName().c_str();
    if (bmsDevice == nullptr && name.startsWith(BMS_NAME_PREFIX)) {
      bmsDevice = new BLEAdvertisedDevice(device);
      BLEDevice::getScan()->stop();
    }
  }
};

static bool connectToBms()
{
  if (bmsDevice == nullptr) {
    BLEScan * scan = BLEDevice::getScan();
    scan->setActiveScan(true);
    scan->start(BMS_SCAN_SECONDS, false);
    scan->clearResults();
    if (bmsDevice == nullptr) {
      return false;  // the module was not heard: is the phone app closed?
    }
  }
  if (bmsClient == nullptr) {
    bmsClient = BLEDevice::createClient();
  }
  if (!bmsClient->connect(bmsDevice)) {
    return false;
  }
  BLERemoteService * service = bmsClient->getService(SERVICE_UUID);
  BLERemoteCharacteristic * notify = service ? service->getCharacteristic(NOTIFY_UUID) : nullptr;
  writeCharacteristic = service ? service->getCharacteristic(WRITE_UUID) : nullptr;
  if (notify == nullptr || writeCharacteristic == nullptr || !notify->canNotify()) {
    bmsClient->disconnect();  // the UUIDs are not those of this module: check them with a scanner
    return false;
  }
  notify->registerForNotify(onNotify);
  xQueueReset(requests);  // requests queued while disconnected are old: the poller sends new ones
  return true;
}

static void bleTask(void *)
{
  BLEDevice::init("");
  BLEDevice::getScan()->setAdvertisedDeviceCallbacks(new ScanCallbacks());
  for (;;) {
    if (bmsClient == nullptr || !bmsClient->isConnected()) {
      if (!connectToBms()) {
        vTaskDelay(pdMS_TO_TICKS(BMS_RECONNECT_MS));
      }
      continue;
    }
    Chunk request;
    if (xQueueReceive(requests, &request, pdMS_TO_TICKS(20)) == pdTRUE) {
      writeCharacteristic->writeValue(request.bytes, request.length,
                                      !writeCharacteristic->canWriteNoResponse());
    }
  }
}

// ------------------------------------------------------------------ Wi-Fi

static uint32_t lastWifiTry = 0;

// The core reconnects by itself (setAutoReconnect). This is the fallback: a fresh begin when the
// link has stayed down for WIFI_RETRY_MS, longer than joining and DHCP take, so a try under way
// is never cut off.
static void keepWifi(uint32_t now)
{
  if (WiFi.status() == WL_CONNECTED) {
    lastWifiTry = now;
    return;
  }
  if (now - lastWifiTry < WIFI_RETRY_MS) {
    return;
  }
  lastWifiTry = now;
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

static void sendPacket()
{
  if (WiFi.status() != WL_CONNECTED) {
    return;  // the packet is dropped; its sequence number shows the gap to the Pi
  }
  udp.beginPacket(piAddress, UDP_PORT);
  udp.write(reinterpret_cast<const uint8_t *>(packet), packetLength);
  udp.endPacket();
}

// ------------------------------------------------------------------ Arduino

static uint32_t lastAdc = 0;
static uint32_t lastDht = 0;
static uint32_t lastSend = 0;

void setup()
{
  pinMode(PIN_BUZZER_A, OUTPUT);
  pinMode(PIN_BUZZER_B, OUTPUT);
  digitalWrite(PIN_BUZZER_A, LOW);
  digitalWrite(PIN_BUZZER_B, LOW);
  analogSetPinAttenuation(PIN_CURRENT_SENSOR, ADC_11db);  // reads up to about 3.1 V
  analogSetPinAttenuation(PIN_BATTERY_VOLTS, ADC_11db);
  dht.begin();
  piAddress.fromString(PI_ADDRESS);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiTry = millis();
  notifications = xQueueCreate(16, sizeof(Chunk));
  requests = xQueueCreate(8, sizeof(Chunk));
  pollRoundMs = lastSend = millis();
  xTaskCreatePinnedToCore(bleTask, "ble", 8192, nullptr, 1, nullptr, 0);
}

void loop()
{
  const uint32_t now = millis();

  if (now - lastAdc >= ADC_PERIOD_MS) {
    lastAdc = now;
    sensorPinMv = analogReadMilliVolts(PIN_CURRENT_SENSOR);
    batteryPinMv = analogReadMilliVolts(PIN_BATTERY_VOLTS);
  }
  if (now - lastDht >= DHT_PERIOD_MS) {
    lastDht = now;
    temperature = dht.readTemperature();  // NaN when the read failed
    humidity = dht.readHumidity();
  }
  wifiRssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;

  Chunk chunk;
  while (xQueueReceive(notifications, &chunk, 0) == pdTRUE) {
    pushBytes(chunk.bytes, chunk.length, now);
  }

  // the buzzer decides first and on its own: it needs neither Wi-Fi nor a reply from the Pi
  updateBuzzer(now, batteryPinMv / 1000.0f * (float)BATTERY_FACTOR);
  const uint8_t level = buzzerOn ? HIGH : LOW;
  digitalWrite(PIN_BUZZER_A, level);
  digitalWrite(PIN_BUZZER_B, level);

  uint8_t command = 0;
  if (requestDue(now, &command)) {
    buildRequest(command, chunk.bytes);
    chunk.length = FRAME_LENGTH;
    xQueueSend(requests, &chunk, 0);
  }

  if ((uint32_t)(now - lastSend) >= SEND_PERIOD_MS) {
    lastSend = now;
    buildPacket(now);
    sendPacket();
  }
  keepWifi(now);
  yield();
}
