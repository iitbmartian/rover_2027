/*
  The power box: reads the battery voltage, a current sensor and a DHT11, listens to the Daly BMS
  over BLE, sounds two buzzers on a low battery, and sends one text line a second to the Pi over
  Wi-Fi (UDP). Board: DOIT ESP32 DEVKIT V1, Arduino-ESP32 core 3.x. See README.md.

  This file only moves data. Every decision is in src/ (power_box_logic.h and the files it uses),
  which is also tested on a PC. The loop never calls delay(), so the buzzers keep to their beat
  whatever Wi-Fi or BLE do. BLE connecting blocks, so it runs in its own task.
*/

#include <BLEDevice.h>
#include <DHT.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "config.h"
#include "src/power_box_logic.h"

// ===== EDIT THESE ON YOUR OWN COMPUTER AND NEVER COMMIT THEM =====
// The network of the rover and the address of the Raspberry Pi on it. PLACEHOLDERS.
static const char * WIFI_SSID = "CHANGE_ME";
static const char * WIFI_PASSWORD = "CHANGE_ME";
static const char * PI_ADDRESS = "192.168.0.50";
// ==================================================================

static BLEUUID SERVICE_UUID((uint16_t)0xFFF0);
static BLEUUID NOTIFY_UUID((uint16_t)0xFFF1);  // BMS to ESP32
static BLEUUID WRITE_UUID((uint16_t)0xFFF2);   // ESP32 to BMS

struct Chunk
{
  uint8_t length;
  uint8_t bytes[64];
};

PowerBox box;
DHT dht(PIN_DHT, DHT11);
WiFiUDP udp;
IPAddress piAddress;
QueueHandle_t notifications;  // Chunk: from the BLE callback to loop()
QueueHandle_t requests;       // Chunk: from loop() to the BLE task

// ------------------------------------------------------------------ BLE, in its own task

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

static void sendPacket(const char * line, size_t length)
{
  if (WiFi.status() != WL_CONNECTED) {
    return;  // the packet is dropped; its sequence number shows the gap to the Pi
  }
  udp.beginPacket(piAddress, UDP_PORT);
  udp.write(reinterpret_cast<const uint8_t *>(line), length);
  udp.endPacket();
}

// ------------------------------------------------------------------ sensors

static uint32_t lastAdc = 0;
static uint32_t lastDht = 0;
static float temperature = NAN;
static float humidity = NAN;

static void readSensors(uint32_t now)
{
  if (now - lastAdc >= ADC_PERIOD_MS) {
    lastAdc = now;
    box.set_pins(analogReadMilliVolts(PIN_CURRENT_SENSOR), analogReadMilliVolts(PIN_BATTERY_VOLTS));
  }
  if (now - lastDht >= DHT_PERIOD_MS) {
    lastDht = now;
    temperature = dht.readTemperature();  // NaN when the read failed
    humidity = dht.readHumidity();
    box.set_climate(temperature, humidity);
  }
  box.set_wifi(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
}

// ------------------------------------------------------------------ Arduino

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
  box.start(millis());
  xTaskCreatePinnedToCore(bleTask, "ble", 8192, nullptr, 1, nullptr, 0);
}

void loop()
{
  const uint32_t now = millis();
  readSensors(now);

  Chunk chunk;
  while (xQueueReceive(notifications, &chunk, 0) == pdTRUE) {
    box.on_bms_bytes(chunk.bytes, chunk.length, now);
  }

  box.tick(now);

  const uint8_t level = box.buzzer_on() ? HIGH : LOW;
  digitalWrite(PIN_BUZZER_A, level);
  digitalWrite(PIN_BUZZER_B, level);

  if (box.take_request(chunk.bytes)) {
    chunk.length = BmsFrames::FRAME_LENGTH;
    xQueueSend(requests, &chunk, 0);
  }
  const char * line = nullptr;
  size_t length = 0;
  if (box.take_packet(&line, &length)) {
    sendPacket(line, length);
  }
  keepWifi(now);
  yield();
}
