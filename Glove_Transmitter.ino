// Glove transmitter - wireless telemetry only, no motor commands.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

const uint8_t GLOVE_MAC[6] = {0xC8,0x85,0x41,0xE2,0xD9,0xE4};
const uint8_t FORKLIFT_MAC[6] = {0x24,0x62,0xAB,0xF0,0x70,0x90};
const uint8_t CHANNEL = 1;
const uint32_t MAGIC = 0x474C5632; // Matching protocol marker: GLV2

struct GloveData {
  uint32_t magic;
  uint32_t sequence;
  float pitch;
  float roll;
  uint16_t fsr1;
  uint16_t fsr2;
  uint32_t status;
};
static_assert(sizeof(GloveData) == 24, "Packet layout mismatch");

// Sensor status: 1 = OK; other values mean do not use angles.
const char *sensorStatus(uint32_t status) {
  switch (status) {
    case 1: return "OK";
    case 2: return "MPU NOT FOUND";
    case 3: return "MPU CONFIG FAILED";
    case 4: return "CALIBRATION FAILED";
    case 5: return "MPU READ ERROR";
    default: return "INVALID/UNKNOWN";
  }
}

void printMAC(const uint8_t *mac) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
    (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
    (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
}

void check(esp_err_t result, const char *operation) {
  if (result == ESP_OK) return;
  Serial.printf("ERROR: %s: %s (%d)\n", operation,
                esp_err_to_name(result), (int)result);
  while (true) delay(1000);
}

void startRadio(const uint8_t *expectedMAC) {
  if (!WiFi.mode(WIFI_STA)) {
    Serial.println("ERROR: WiFi station mode failed");
    while (true) delay(1000);
  }
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false); // Leave radio on, disconnect from any router.
  WiFi.setSleep(false);
  delay(200);
  check(esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE), "Set channel");
  uint8_t actualMAC[6];
  check(esp_wifi_get_mac(WIFI_IF_STA, actualMAC), "Read station MAC");
  Serial.print("Actual station MAC: "); printMAC(actualMAC); Serial.println();
  if (memcmp(actualMAC, expectedMAC, 6) != 0) {
    Serial.print("WARNING: Expected MAC "); printMAC(expectedMAC); Serial.println();
    Serial.println("Check whether the correct board has this sketch.");
  }
  uint8_t primary;
  wifi_second_chan_t secondary;
  check(esp_wifi_get_channel(&primary, &secondary), "Read channel");
  Serial.printf("Wi-Fi channel: %u\n", (unsigned)primary);
  check(esp_now_init(), "ESP-NOW init");
}
#include <Wire.h>

const int FSR1_PIN = 34;
const int FSR2_PIN = 35;
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const uint32_t SEND_INTERVAL = 50;
uint8_t mpuAddress = 0x68;
float gyroXoffset = 0, gyroYoffset = 0;
float pitch = 0, roll = 0;
float neutralPitch = 0, neutralRoll = 0;
uint32_t status = 0;
bool calibrated = false;
bool previousValid = false;
uint32_t sequence = 0;
unsigned long lastTime = 0, lastSend = 0, lastPrint = 0;
QueueHandle_t deliveryQueue;
bool pending = false;
int lastDelivery = -1;
unsigned long pendingSince = 0;
uint32_t sendOK = 0, sendFail = 0, submitFail = 0;

// ESP-IDF changed the send callback signature in v5.5.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void onSent(const esp_now_send_info_t *info, esp_now_send_status_t result) {
  (void)info;
#else
void onSent(const uint8_t *mac, esp_now_send_status_t result) {
  (void)mac;
#endif
  int value = (result == ESP_NOW_SEND_SUCCESS) ? 1 : 0;
  xQueueOverwrite(deliveryQueue, &value);
}

bool deviceAt(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

int16_t read16() {
  uint16_t high = (uint16_t)Wire.read();
  uint16_t low = (uint16_t)Wire.read();
  return (int16_t)((high << 8) | low);
}

bool readRaw(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)mpuAddress, (size_t)14, true) != 14) return false;
  ax = read16(); ay = read16(); az = read16();
  read16(); // Temperature
  gx = read16(); gy = read16();
  read16(); // Gyro Z
  return true;
}

int readFSR(int pin) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return sum / 8;
}

float wrapAngle(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void initSensor() {
  if (deviceAt(0x68)) mpuAddress = 0x68;
  else if (deviceAt(0x69)) mpuAddress = 0x69;
  else { status = 2; return; }

  if (!writeRegister(0x6B, 0x00) ||
      !writeRegister(0x1B, 0x00) ||
      !writeRegister(0x1C, 0x00)) {
    status = 3; return;
  }
  delay(100);
  Serial.printf("MPU I2C address: 0x%02X\n", (unsigned)mpuAddress);
  Serial.println("Hold hand straight, palm down, no FSR pressure.");
  delay(3000);
  Serial.println("Calibrating: keep still...");
  long sx = 0, sy = 0, sz = 0, sgx = 0, sgy = 0;
  int good = 0;
  for (int n = 0; n < 300; n++) {
    int16_t ax, ay, az, gx, gy;
    if (readRaw(ax, ay, az, gx, gy)) {
      sx += ax; sy += ay; sz += az; sgx += gx; sgy += gy; good++;
    }
    delay(5);
  }
  if (good < 280) { status = 4; return; }
  float ax = sx / (float)good;
  float ay = sy / (float)good;
  float az = sz / (float)good;
  float g = sqrtf(ax*ax + ay*ay + az*az) / 16384.0f;
  if (g < 0.8f || g > 1.2f) { status = 4; return; }
  gyroXoffset = sgx / (float)good;
  gyroYoffset = sgy / (float)good;
  neutralRoll = atan2f(ay, az) * 57.2958f;
  neutralPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.2958f;
  roll = neutralRoll; pitch = neutralPitch;
  calibrated = true; previousValid = true; status = 1;
  Serial.printf("Calibration complete | neutral pitch: %.1f roll: %.1f\n",
                neutralPitch, neutralRoll);
}

void updateAngles() {
  if (!calibrated) return;
  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0f;
  lastTime = now;
  int16_t axr, ayr, azr, gxr, gyr;
  if (!readRaw(axr, ayr, azr, gxr, gyr)) {
    status = 5; previousValid = false; return;
  }
  float gx = (gxr - gyroXoffset) / 131.0f;
  float gy = (gyr - gyroYoffset) / 131.0f;
  float ax = axr / 16384.0f;
  float ay = ayr / 16384.0f;
  float az = azr / 16384.0f;
  float accRoll = atan2f(ay, az) * 57.2958f;
  float accPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.2958f;
  if (!previousValid || dt > 0.1f) {
    roll = accRoll; pitch = accPitch;
  } else {
    // Preserve gyro/accelerometer complementary filtering.
    float alpha = 0.5f / (0.5f + dt);
    roll = wrapAngle(roll + gx*dt);
    roll = wrapAngle(roll + (1.0f-alpha)*wrapAngle(accRoll-roll));
    pitch = alpha*(pitch + gy*dt) + (1.0f-alpha)*accPitch;
  }
  previousValid = true; status = 1;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== GLOVE TRANSMITTER V2 ===");
  analogReadResolution(12);
  analogSetPinAttenuation(FSR1_PIN, ADC_11db);
  analogSetPinAttenuation(FSR2_PIN, ADC_11db);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  startRadio(GLOVE_MAC);
  deliveryQueue = xQueueCreate(1, sizeof(int));
  if (!deliveryQueue) {
    Serial.println("ERROR: delivery queue allocation");
    while (true) delay(1000);
  }
  check(esp_now_register_send_cb(onSent), "Register send callback");
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, FORKLIFT_MAC, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  check(esp_now_add_peer(&peer), "Add forklift peer");
  Serial.print("Destination: "); printMAC(FORKLIFT_MAC); Serial.println();
  Serial.println("ESP-NOW READY");
  initSensor();
  lastTime = micros();
  Serial.printf("Sensor: %s | Transmission started\n", sensorStatus(status));
  // Send even if the sensor failed: receiver can distinguish radio vs sensor failure.
}

void loop() {
  updateAngles();
  int result;
  if (xQueueReceive(deliveryQueue, &result, 0) == pdTRUE) {
    pending = false; lastDelivery = result;
    if (result == 1) sendOK++; else sendFail++;
  }
  unsigned long now = millis();
  if (pending && now - pendingSince > 1000) {
    pending = false; lastDelivery = -1;
    Serial.println("WARNING: send callback timeout");
  }
  if (!pending && now - lastSend >= SEND_INTERVAL) {
    lastSend = now;
    GloveData p = {};
    p.magic = MAGIC; p.sequence = sequence++;
    p.pitch = calibrated ? pitch - neutralPitch : 0;
    p.roll = calibrated ? wrapAngle(roll - neutralRoll) : 0;
    p.fsr1 = readFSR(FSR1_PIN); p.fsr2 = readFSR(FSR2_PIN);
    p.status = status;
    esp_err_t err = esp_now_send(FORKLIFT_MAC, (const uint8_t*)&p, sizeof(p));
    if (err == ESP_OK) { pending = true; pendingSince = now; }
    else { submitFail++; lastDelivery = -1; Serial.printf("Send request error: %s\n", esp_err_to_name(err)); }
  }
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("TX | Packet: %lu | Pitch: %.1f | Roll: %.1f | FSR1: %d | FSR2: %d | Sensor: %s | Delivery: %s | OK: %lu FAIL: %lu ERR: %lu\n",
      (unsigned long)sequence, pitch-neutralPitch, wrapAngle(roll-neutralRoll),
      readFSR(FSR1_PIN), readFSR(FSR2_PIN), sensorStatus(status),
      lastDelivery == 1 ? "ACK" : lastDelivery == 0 ? "FAILED" : "WAITING/ERROR",
      (unsigned long)sendOK, (unsigned long)sendFail, (unsigned long)submitFail);
  }
  delay(5);
}
