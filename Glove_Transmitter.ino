// Glove_Final.ino  -  GLOVE ESP32 (stays on the laptop USB)
// Reads the MPU6050 and two FSRs, works out the command and sends it to the
// forklift over ESP-NOW. Upload Forklift_Final.ino to the forklift ESP32.
// Board: ESP32 Dev Module. Serial Monitor: 115200 baud, any line ending.
//
// Controls:
//   Type START and press Send -> controls ON  (hand must be level, fingers released)
//   Type STOP  and press Send -> controls OFF (forklift stops)
//   (A single S could not be used: the USB serial line receives constant noise.)
//   Tilt forward / back           -> FORWARD / BACKWARD
//   Tilt left / right             -> ROTATE LEFT / ROTATE RIGHT (spin in place)
//   Forward or back + a side tilt -> the four diagonals
//   Index finger FSR held         -> LIFT UP   (moves while held, no time limit)
//   Middle finger FSR held        -> LIFT DOWN (moves while held, no time limit)
//   Both FSRs                     -> STOP
// No serial re-zero. To recalibrate, hold palm down and press EN on the ESP32.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ---------------- TUNING (same as the approved test sketch) ----------------
const float DRIVE_ON = 25.0f;  // pitch needed to START forward/backward
const float DRIVE_OFF = 15.0f; // pitch must fall below this to STOP
const float TURN_ON = 15.0f;   // roll needed to START a turn or diagonal
const float TURN_OFF = 10.0f;  // roll must fall below this to stop turning
const uint32_t GESTURE_HOLD_MS = 400;
const float FILTER_TAU_MS = 200.0f;
const int FSR_PRESS = 500, FSR_RELEASE = 250;
// Backward diagonals: true = steer like reversing a car (as in your earlier
// V6 tests, where backward-left was recorded with a right roll). Set false to swap.
const bool REVERSE_STEER_INVERT = true;
// ---------------------------------------------------------------------------

const uint8_t GLOVE_MAC[6] = {0xC8, 0x85, 0x41, 0xE2, 0xD9, 0xE4};
const uint8_t FORKLIFT_MAC[6] = {0x24, 0x62, 0xAB, 0xEF, 0xDF, 0xC8};
const uint8_t CHANNEL = 1;
const int SDA_PIN = 21, SCL_PIN = 22, FSR1_PIN = 34, FSR2_PIN = 35;
const uint32_t SEND_MS = 50, PRINT_MS = 500, FEEDBACK_FRESH_MS = 1000;
const float RAD2DEG = 57.2958f;

// ---------- Types (must stay above every function for the Arduino IDE) ----------
enum Cmd : uint8_t
{
  STOP = 0,
  FORWARD,
  BACKWARD,
  ROTATE_LEFT,
  ROTATE_RIGHT,
  FORWARD_LEFT,
  FORWARD_RIGHT,
  BACKWARD_LEFT,
  BACKWARD_RIGHT,
  LIFT_UP,
  LIFT_DOWN,
  CMD_COUNT
};
enum FkState : uint8_t
{
  FK_OBEYING = 0,
  FK_OFF,
  FK_NEEDS_RESTART,
  FK_PAUSE
};

const uint32_t MAGIC_CMD = 0x47465733; // "GFW3"
const uint32_t MAGIC_FB = 0x46465733;  // "FFW3"
const uint8_t VERSION = 4;

struct __attribute__((packed)) CommandPacket
{
  uint32_t magic;
  uint8_t version;
  uint32_t bootId;
  uint32_t seq;
  uint8_t enabled;
  uint8_t cmd;
  float pitch;
  float roll;
  uint16_t fsr1;
  uint16_t fsr2;
};
struct __attribute__((packed)) FeedbackPacket
{
  uint32_t magic;
  uint8_t version;
  uint32_t seq;
  uint32_t gloveSeq;
  uint8_t applied;
  uint8_t state;
  int16_t left;
  int16_t right;
  int8_t lift;
  uint8_t limits; // bit0 upper pressed, bit1 lower pressed, bit2 lift blocked
};
static_assert(sizeof(CommandPacket) == 27, "CommandPacket size");
static_assert(sizeof(FeedbackPacket) == 21, "FeedbackPacket size");

struct Dir
{
  int drive, turn;
};

// ---------- Names ----------
const char *cmdName(uint8_t c)
{
  static const char *n[] = {"STOP", "FORWARD", "BACKWARD", "ROTATE LEFT", "ROTATE RIGHT",
                            "FORWARD LEFT", "FORWARD RIGHT", "BACKWARD LEFT", "BACKWARD RIGHT",
                            "LIFT UP", "LIFT DOWN"};
  return c < CMD_COUNT ? n[c] : "?";
}
const char *fkStateName(uint8_t s)
{
  switch (s)
  {
  case FK_OBEYING:
    return "obeying";
  case FK_OFF:
    return "waiting for START";
  case FK_PAUSE:
    return "motor pause";
  case FK_NEEDS_RESTART:
    return "link was lost";
  }
  return "?";
}

// ---------- MPU6050 ----------
uint8_t mpuAddr = 0x68;
bool mpuOk = false, prevValid = false;
float gyroOffX = 0, gyroOffY = 0;
float pitch = 0, roll = 0, neutralPitch = 0, neutralRoll = 0;
uint32_t lastMicros = 0;

float wrapAngle(float a)
{
  while (a > 180.0f)
    a -= 360.0f;
  while (a < -180.0f)
    a += 360.0f;
  return a;
}
bool writeReg(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}
int16_t read16()
{
  uint16_t h = Wire.read(), l = Wire.read();
  return int16_t((h << 8) | l);
}
bool readRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz)
{
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom(mpuAddr, (size_t)14, true) != 14)
    return false;
  ax = read16();
  ay = read16();
  az = read16();
  read16();
  gx = read16();
  gy = read16();
  gz = read16();
  return ax || ay || az;
}
float accPitchOf(float ax, float ay, float az) { return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG; }
float accRollOf(float ay, float az) { return atan2f(ay, az) * RAD2DEG; }

bool startMpu()
{
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0)
    mpuAddr = 0x68;
  else
  {
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() != 0)
      return false;
    mpuAddr = 0x69;
  }
  return writeReg(0x6B, 0x00) && writeReg(0x1B, 0x00) && writeReg(0x1C, 0x00);
}

bool calibrate()
{
  Serial.println("CALIBRATING | Hold palm down and still for about 2 seconds...");
  long sx = 0, sy = 0, sz = 0, sgx = 0, sgy = 0;
  int good = 0;
  bool still = true;
  float minP = 999, maxP = -999, minR = 999, maxR = -999;
  for (int i = 0; i < 300; ++i)
  {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRaw(ax, ay, az, gx, gy, gz))
    {
      float p = accPitchOf(ax, ay, az), r = accRollOf(ay, az);
      minP = fminf(minP, p);
      maxP = fmaxf(maxP, p);
      minR = fminf(minR, r);
      maxR = fmaxf(maxR, r);
      if (abs(gx) > 25 * 131 || abs(gy) > 25 * 131 || abs(gz) > 25 * 131)
        still = false;
      sx += ax;
      sy += ay;
      sz += az;
      sgx += gx;
      sgy += gy;
      ++good;
    }
    delay(5);
  }
  if (good < 250)
  {
    Serial.println("CALIBRATION FAILED | Too few readings. Check SDA/SCL wires.");
    return false;
  }
  if (!still || maxP - minP > 12.0f || maxR - minR > 15.0f)
  {
    Serial.printf("CALIBRATION FAILED | Hand moved (pitch range %.1f, roll range %.1f). Retrying...\n", maxP - minP, maxR - minR);
    return false;
  }
  float ax = sx / (float)good, ay = sy / (float)good, az = sz / (float)good;
  float g = sqrtf(ax * ax + ay * ay + az * az) / 16384.0f;
  if (g < 0.8f || g > 1.2f)
  {
    Serial.printf("CALIBRATION FAILED | Gravity reads %.2f g.\n", g);
    return false;
  }
  gyroOffX = sgx / (float)good;
  gyroOffY = sgy / (float)good;
  pitch = neutralPitch = accPitchOf(ax, ay, az);
  roll = neutralRoll = accRollOf(ay, az);
  lastMicros = micros();
  prevValid = true;
  Serial.printf("CALIBRATED | Neutral pitch %.1f, roll %.1f\n", neutralPitch, neutralRoll);
  return true;
}

bool updateAngles(float &relP, float &relR)
{
  uint32_t now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  lastMicros = now;
  int16_t ax, ay, az, gx, gy, gz;
  if (!readRaw(ax, ay, az, gx, gy, gz))
  {
    prevValid = false;
    return false;
  }
  float gX = (gx - gyroOffX) / 131.0f, gY = (gy - gyroOffY) / 131.0f;
  float aR = accRollOf(ay / 16384.0f, az / 16384.0f);
  float aP = accPitchOf(ax / 16384.0f, ay / 16384.0f, az / 16384.0f);
  if (!prevValid || dt > 0.1f)
  {
    roll = aR;
    pitch = aP;
  }
  else
  {
    float alpha = 0.5f / (0.5f + dt);
    roll = wrapAngle(roll + gX * dt);
    roll = wrapAngle(roll + (1.0f - alpha) * wrapAngle(aR - roll));
    pitch = alpha * (pitch + gY * dt) + (1.0f - alpha) * aP;
  }
  prevValid = true;
  relP = pitch - neutralPitch;
  relR = wrapAngle(roll - neutralRoll);
  return true;
}

uint16_t readFSR(int pin)
{
  uint32_t s = 0;
  for (int i = 0; i < 8; ++i)
    s += analogRead(pin);
  return s / 8;
}

// ---------- Gesture interpretation ----------
float hp[3] = {}, hr[3] = {}, fP = 0, fR = 0;
int hIdx = 0;
bool filterReady = false;
uint32_t filterAt = 0;
Dir current = {0, 0}, pending = {0, 0};
bool hasPending = false;
uint32_t pendingSince = 0;
Cmd driveCmd = STOP;
bool fsr1Down = false, fsr2Down = false;

float median3(float a, float b, float c) { return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c)); }

void smooth(float p, float r, uint32_t now)
{
  if (!filterReady)
  {
    for (int i = 0; i < 3; ++i)
    {
      hp[i] = p;
      hr[i] = r;
    }
    fP = p;
    fR = r;
    filterAt = now;
    filterReady = true;
    return;
  }
  hp[hIdx] = p;
  hr[hIdx] = r;
  hIdx = (hIdx + 1) % 3;
  float mP = median3(hp[0], hp[1], hp[2]);
  float mR = fR + median3(wrapAngle(hr[0] - fR), wrapAngle(hr[1] - fR), wrapAngle(hr[2] - fR));
  float dt = constrain((float)(now - filterAt), 1.0f, 120.0f);
  float a = dt / (FILTER_TAU_MS + dt);
  fP += a * (mP - fP);
  fR = wrapAngle(fR + a * wrapAngle(mR - fR));
  filterAt = now;
}

int axisState(float v, int prev, float on, float off)
{
  if (v >= on)
    return 1;
  if (v <= -on)
    return -1;
  if (prev == 1 && v > off)
    return 1;
  if (prev == -1 && v < -off)
    return -1;
  return 0;
}

Dir interpret(float p, float r)
{
  int d = axisState(p, current.drive, DRIVE_ON, DRIVE_OFF);
  float steer = (d < 0 && REVERSE_STEER_INVERT) ? -r : r; // +steer = left
  int t = axisState(steer, current.turn, TURN_ON, TURN_OFF);
  return {d, t};
}

Cmd toCmd(Dir d)
{
  if (d.drive > 0)
    return d.turn > 0 ? FORWARD_LEFT : d.turn < 0 ? FORWARD_RIGHT
                                                  : FORWARD;
  if (d.drive < 0)
    return d.turn > 0 ? BACKWARD_LEFT : d.turn < 0 ? BACKWARD_RIGHT
                                                   : BACKWARD;
  if (d.turn > 0)
    return ROTATE_LEFT;
  if (d.turn < 0)
    return ROTATE_RIGHT;
  return STOP;
}

bool sameDir(Dir a, Dir b) { return a.drive == b.drive && a.turn == b.turn; }

void resetGesture()
{
  current = {0, 0};
  hasPending = false;
  driveCmd = STOP;
}

Cmd confirmDrive(uint32_t now)
{
  Dir seen = interpret(fP, fR);
  if (seen.drive == 0 && seen.turn == 0)
  {
    resetGesture();
    return STOP;
  }
  if (sameDir(seen, current))
  {
    hasPending = false;
    return driveCmd;
  }
  if (!hasPending || !sameDir(seen, pending))
  {
    pending = seen;
    hasPending = true;
    pendingSince = now;
  }
  if (now - pendingSince < GESTURE_HOLD_MS)
  {
    if (current.drive != 0 || current.turn != 0)
    {
      current = {0, 0};
      driveCmd = STOP;
    }
    return driveCmd;
  }
  current = pending;
  hasPending = false;
  return driveCmd = toCmd(current);
}

Cmd finalCommand(Cmd drive, uint16_t f1, uint16_t f2)
{
  fsr1Down = fsr1Down ? f1 > FSR_RELEASE : f1 >= FSR_PRESS;
  fsr2Down = fsr2Down ? f2 > FSR_RELEASE : f2 >= FSR_PRESS;
  if (fsr1Down && fsr2Down)
    return STOP;
  if (fsr1Down)
    return LIFT_UP;
  if (fsr2Down)
    return LIFT_DOWN;
  return drive;
}

bool handLevel() { return fabsf(fP) < DRIVE_OFF && fabsf(fR) < TURN_OFF; }

// ---------- Radio ----------
portMUX_TYPE fbMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool fbNew = false;
FeedbackPacket fbIncoming;
FeedbackPacket feedback = {};
uint32_t feedbackAt = 0;
bool haveFeedback = false;

void handleFeedback(const uint8_t *mac, const uint8_t *data, int len)
{
  if (len != (int)sizeof(FeedbackPacket) || memcmp(mac, FORKLIFT_MAC, 6) != 0)
    return;
  FeedbackPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != MAGIC_FB || p.version != VERSION)
    return;
  portENTER_CRITICAL(&fbMux);
  fbIncoming = p;
  fbNew = true;
  portEXIT_CRITICAL(&fbMux);
}

#if ESP_IDF_VERSION_MAJOR >= 5
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleFeedback(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleFeedback(mac, data, len); }
#endif

bool startRadio()
{
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  uint8_t mac[6];
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("This board MAC %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (memcmp(mac, GLOVE_MAC, 6) != 0)
    Serial.println("WARNING | This is not the glove MAC in the code. Wrong board?");
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  if (esp_now_init() != ESP_OK)
    return false;
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, FORKLIFT_MAC, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// ---------- State ----------
bool radioOk = false, controlsOn = false, readOk = true;
uint32_t bootId = 0, seq = 0, onSeq = 0; // onSeq: first packet sent while ON
uint32_t lastSample = 0, lastSend = 0, lastPrint = 0;
float relP = 0, relR = 0;
uint16_t f1 = 0, f2 = 0;
Cmd cmd = STOP, lastPrintedCmd = STOP;

void sendCommand()
{
  CommandPacket p;
  p.magic = MAGIC_CMD;
  p.version = VERSION;
  p.bootId = bootId;
  p.seq = ++seq;
  p.enabled = controlsOn ? 1 : 0;
  p.cmd = controlsOn ? cmd : STOP;
  p.pitch = relP;
  p.roll = relR;
  p.fsr1 = f1;
  p.fsr2 = f2;
  esp_now_send(FORKLIFT_MAC, (const uint8_t *)&p, sizeof(p));
}

void turnOff(const char *why)
{
  controlsOn = false;
  resetGesture();
  cmd = STOP;
  Serial.println(why);
  sendCommand();
}

void tryTurnOn()
{
  if (!readOk)
  {
    Serial.println("START RECEIVED | Still OFF: MPU read error.");
    return;
  }
  if (fsr1Down || fsr2Down || f1 >= FSR_PRESS || f2 >= FSR_PRESS)
  {
    Serial.println("START RECEIVED | Still OFF: release both FSRs, then type START.");
    return;
  }
  if (!handLevel())
  {
    Serial.printf("START RECEIVED | Still OFF: hold your hand level first (pitch %.1f, roll %.1f), then type START.\n", fP, fR);
    return;
  }
  resetGesture();
  controlsOn = true;
  onSeq = seq + 1;
  Serial.println("START RECEIVED | CONTROLS ON");
  if (!haveFeedback || millis() - feedbackAt > FEEDBACK_FRESH_MS)
    Serial.println("NOTE | No reply from the forklift yet. Is it powered on?");
}

// The glove's USB serial line is receiving a constant stream of stray bytes
// (noise), so a single S cannot be told apart from it. Instead the glove looks
// for the whole word START or STOP anywhere in the incoming bytes. Noise
// essentially never spells these words by chance. Upper or lower case both work.
char tail[8] = {}; // last few bytes received, as upper case letters
uint32_t noiseBytes = 0, lastNoiseReport = 0;

bool tailEndsWith(const char *word)
{
  size_t n = strlen(word), t = strlen(tail);
  return t >= n && strcmp(tail + t - n, word) == 0;
}

void readSerial(uint32_t now)
{
  while (Serial.available())
  {
    int c = Serial.read();
    if (c >= 'a' && c <= 'z')
      c -= 32;
    if (c < 'A' || c > 'Z')
    { // not a letter: count as noise unless it is a line ending/space
      if (c != '\r' && c != '\n' && c != ' ')
        ++noiseBytes;
      tail[0] = 0;
      continue;
    }
    size_t t = strlen(tail);
    if (t >= sizeof(tail) - 1)
    {
      memmove(tail, tail + 1, t);
      t--;
    }
    tail[t] = (char)c;
    tail[t + 1] = 0;
    if (tailEndsWith("START"))
    {
      tail[0] = 0;
      if (controlsOn)
        Serial.println("START RECEIVED | Already ON");
      else
        tryTurnOn();
    }
    else if (tailEndsWith("STOP"))
    {
      tail[0] = 0;
      if (controlsOn)
        turnOff("STOP RECEIVED | CONTROLS OFF");
      else
        Serial.println("STOP RECEIVED | Already OFF");
    }
  }
  if (noiseBytes > 0 && now - lastNoiseReport >= 5000)
  {
    Serial.printf("SERIAL NOISE | %lu stray bytes in the last 5 s (ignored)\n", (unsigned long)noiseBytes);
    noiseBytes = 0;
    lastNoiseReport = now;
  }
}

void setup()
{
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== GLOVE FINAL | Controls start OFF. Type START to turn on, STOP to turn off ===");
  analogReadResolution(12);
  analogSetPinAttenuation(FSR1_PIN, ADC_11db);
  analogSetPinAttenuation(FSR2_PIN, ADC_11db);
  bootId = esp_random() | 1;
  radioOk = startRadio();
  Serial.println(radioOk ? "ESP-NOW ready, channel 1" : "ERROR | ESP-NOW setup failed");
  mpuOk = startMpu();
  if (!mpuOk)
  {
    Serial.println("ERROR | MPU6050 not found. Check 3V3, GND, SDA 21, SCL 22.");
    return;
  }
  Serial.println("Hold palm down and still. Calibration starts in 3 seconds...");
  uint32_t t0 = millis();
  while (millis() - t0 < 3000)
  {
    sendCommand();
    delay(SEND_MS);
  } // keep the forklift stopped
  while (!calibrate())
  {
    sendCommand();
    delay(1500);
  }
  while (Serial.available())
    Serial.read(); // drop anything typed during startup
  Serial.println("GLOVE READY | Controls OFF. Hold your hand level and type START.");
}

void loop()
{
  uint32_t now = millis();

  if (fbNew)
  {
    portENTER_CRITICAL(&fbMux);
    feedback = fbIncoming;
    fbNew = false;
    portEXIT_CRITICAL(&fbMux);
    feedbackAt = now;
    haveFeedback = true;
    if (controlsOn && feedback.state == FK_NEEDS_RESTART && (int32_t)(feedback.gloveSeq - onSeq) >= 0)
      turnOff("LINK WAS LOST | Forklift stopped for safety. Controls OFF. Type START to turn on again.");
  }

  if (!mpuOk)
  {
    if (now - lastSend >= SEND_MS)
    {
      lastSend = now;
      sendCommand();
    }
    if (now - lastPrint >= 2000)
    {
      lastPrint = now;
      Serial.println("ERROR | No MPU6050. Forklift held at STOP.");
    }
    return;
  }

  readSerial(now);

  if (now - lastSample >= 5)
  {
    lastSample = now;
    readOk = updateAngles(relP, relR);
    f1 = readFSR(FSR1_PIN);
    f2 = readFSR(FSR2_PIN);
    if (!readOk)
    {
      filterReady = false;
      resetGesture();
      cmd = STOP;
      if (controlsOn)
        turnOff("MPU READ ERROR | Controls OFF. Check the sensor wires, then type START.");
    }
    else
    {
      smooth(relP, relR, now);
      Cmd c = finalCommand(confirmDrive(now), f1, f2);
      cmd = controlsOn ? c : STOP;
      if (controlsOn && c != lastPrintedCmd)
      {
        Serial.printf(">>> CHANGE | %s -> %s\n", cmdName(lastPrintedCmd), cmdName(c));
      }
      lastPrintedCmd = controlsOn ? c : STOP;
    }
  }

  if (now - lastSend >= SEND_MS)
  {
    lastSend = now;
    sendCommand();
  }

  if (now - lastPrint >= PRINT_MS)
  {
    lastPrint = now;
    bool fresh = haveFeedback && now - feedbackAt <= FEEDBACK_FRESH_MS;
    char fk[160];
    if (fresh)
    {
      const char *lift = feedback.lift > 0 ? "UP" : feedback.lift < 0 ? "DOWN"
                                                                      : "STOP";
      const char *lim = (feedback.limits & 3) == 3 ? " | LIMITS: BOTH PRESSED (check wires)"
                        : (feedback.limits & 1)    ? " | UPPER LIMIT"
                        : (feedback.limits & 2)    ? " | LOWER LIMIT"
                                                   : "";
      snprintf(fk, sizeof(fk), "Forklift: %s (L:%d R:%d Lift:%s, %s)%s%s", cmdName(feedback.applied),
               feedback.left, feedback.right, lift, fkStateName(feedback.state), lim,
               (feedback.limits & 4) ? " - LIFT BLOCKED" : "");
    }
    else
    {
      snprintf(fk, sizeof(fk), "Forklift: NO REPLY");
    }
    Serial.printf("%s | Pitch: %6.1f Roll: %6.1f | FSR1: %4u FSR2: %4u | Glove: %-14s | %s\n",
                  controlsOn ? "ON " : "OFF", fP, fR, f1, f2, cmdName(cmd), fk);
  }
}
