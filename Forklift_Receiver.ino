// V6 fixed-speed integration. Verify with motor power disconnected first.
// Compatible with the existing Glove_Transmitter V2 sketch (GLV2).
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

// ToF previously failed initialization. Enable ONLY after mounting/calibrating it.
// Both NC mechanical limit switches are required in either configuration.
#define USE_TOF 0
// Change to 1 ONLY after both NC switches and external pull-ups are verified.
#define LIFT_ENABLED 0
#if USE_TOF
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#endif

const uint8_t GLOVE_MAC[6] = {0xC8, 0x85, 0x41, 0xE2, 0xD9, 0xE4};
const uint8_t FORKLIFT_MAC[6] = {0x24, 0x62, 0xAB, 0xF0, 0x70, 0x90};
const uint8_t CHANNEL = 1;
const uint32_t MAGIC = 0x474C5632; // Matching protocol marker: GLV2

struct GloveData
{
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
const char *sensorStatus(uint32_t status)
{
  switch (status)
  {
  case 1:
    return "OK";
  case 2:
    return "MPU NOT FOUND";
  case 3:
    return "MPU CONFIG FAILED";
  case 4:
    return "CALIBRATION FAILED";
  case 5:
    return "MPU READ ERROR";
  default:
    return "INVALID/UNKNOWN";
  }
}

void printMAC(const uint8_t *mac)
{
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
                (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
}

void check(esp_err_t result, const char *operation)
{
  if (result == ESP_OK)
    return;
  Serial.printf("ERROR: %s: %s (%d)\n", operation,
                esp_err_to_name(result), (int)result);
  while (true)
    delay(1000);
}

void startRadio(const uint8_t *expectedMAC)
{
  if (!WiFi.mode(WIFI_STA))
  {
    Serial.println("ERROR: WiFi station mode failed");
    while (true)
      delay(1000);
  }
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false); // Leave radio on, disconnect from any router.
  WiFi.setSleep(false);
  delay(200);
  check(esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE), "Set channel");
  uint8_t actualMAC[6];
  check(esp_wifi_get_mac(WIFI_IF_STA, actualMAC), "Read station MAC");
  Serial.print("Actual station MAC: ");
  printMAC(actualMAC);
  Serial.println();
  if (memcmp(actualMAC, expectedMAC, 6) != 0)
  {
    Serial.print("WARNING: Expected MAC ");
    printMAC(expectedMAC);
    Serial.println();
    Serial.println("Check whether the correct board has this sketch.");
  }
  uint8_t primary;
  wifi_second_chan_t secondary;
  check(esp_wifi_get_channel(&primary, &secondary), "Read channel");
  Serial.printf("Wi-Fi channel: %u\n", (unsigned)primary);
  check(esp_now_init(), "ESP-NOW init");
}

const unsigned long TIMEOUT = 250;

struct ReceivedPacket
{
  uint8_t mac[6];
  int length;
  unsigned long receivedAt;
  GloveData data;
};
QueueHandle_t packetQueue;
ReceivedPacket latest = {};
bool received = false;
unsigned long lastPrint = 0;
unsigned long lastRejectPrint = 0;
uint32_t accepted = 0, rejected = 0;

#if ESP_IDF_VERSION_MAJOR >= 5
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
  const uint8_t *mac = info->src_addr;
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len)
{
#endif
  ReceivedPacket p = {};
  memcpy(p.mac, mac, 6);
  p.length = len;
  p.receivedAt = millis();
  if (len == sizeof(GloveData))
    memcpy(&p.data, data, sizeof(GloveData));
  xQueueOverwrite(packetQueue, &p);
}

void disableMotorOutputs()
{
  // Set outputs low before any initialization.
  const int pins[] = {32, 33, 21, 22, 18, 19, 25, 26, 27, 14};
  for (int pin : pins)
  {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

// Tuning values from the nine labelled gesture readings.
const float DRIVE_ON = 18.0f, DRIVE_OFF = 10.0f;
const float TURN_ON = 9.0f, TURN_OFF = 6.0f;
const float REV_TURN_ON = 10.0f, REV_TURN_OFF = 6.0f;
const float FWD_TURN_ON = 16.0f, FWD_TURN_OFF = 9.0f;
const int FULL_POWER = 255; // reporting convention only; GPIO is digital
const int FSR_PRESS = 500, FSR_RELEASE = 250;
const unsigned long NEUTRAL_HOLD = 300;
const unsigned long CAL_TIME = 1500;
const unsigned long STARTUP_PREP = 3000;
const unsigned long ARM_HOLD = 700;
const unsigned long LIFT_MAX_MS = 100; // Commissioning: one pulse per press.
const unsigned long MOTOR_PAUSE_MS = 100;
const int ENA = 32, IN1 = 21, IN2 = 22, ENB = 33, IN3 = 18, IN4 = 19;
const int RPWM = 25, LPWM = 26, REN = 27, LEN = 14;
const int UPPER_LIMIT = 34, LOWER_LIMIT = 35;
bool masterArmed = false, autoCalPending = true, prepStarted = false;
bool manualCalibration = false, serialArmPending = false;
int armStage = 0;
bool armTiming = false;
unsigned long armSince = 0, prepSince = 0;
int actualLeft = 0, actualRight = 0, actualLift = 0;
unsigned long motorStoppedAt = 0, liftStartedAt = 0;
const char *hardwareStatus = "STOP";
#if USE_TOF
Adafruit_VL53L0X tof;
bool tofReady = false, tofValid = false, tofBlocked = true;
unsigned long tofAt = 0;
uint16_t distanceMM = 0;
#endif
const unsigned long GESTURE_HOLD = 250;
const unsigned long MAX_CONFIRM_GAP = 120;
const float FILTER_TAU_MS = 100.0f;
const float CAL_P_SPAN = 8.0f, CAL_R_SPAN = 10.0f;

struct Command
{
  const char *name;
  int left, right; // Signed fixed power: +255 forward, -255 reverse, 0 off.
  const char *lift;
};
Command command = {"STOP", 0, 0, "STOP"};
const char *why = "WAITING FOR SIGNAL";
// Before N, offsets are illustrative only; never arm from these defaults.
float neutralP = -2.3f, neutralR = -16.0f;
float pRel = 0, rRel = 0, steer = 0;
float rawP = 0, rawR = 0;
float pHistory[3] = {}, rHistory[3] = {};
int histIndex = 0;
bool filterReady = false;
unsigned long filterAt = 0;
int pendingDrive = 0, pendingTurn = 0;
bool pendingGesture = false;
unsigned long pendingSince = 0, pendingLast = 0;
const char *calError = "HOLD NEUTRAL AND SEND N";
int driveState = 0, turnState = 0, liftState = 0;
bool fsr1Active = false, fsr2Active = false;
bool calibrated = false, calibrating = false, armed = false;
bool haveSequence = false, neutralTiming = false;
uint32_t previousSequence = 0;
unsigned long neutralSince = 0, calStart = 0;
int calCount = 0;
float sumP = 0, sumR = 0, minP = 0, maxP = 0, minR = 0, maxR = 0;
float calRollAnchor = 0;

float clampF(float x, float lo, float hi)
{
  return fminf(hi, fmaxf(lo, x));
}
float wrap(float a)
{
  while (a > 180.0f)
    a -= 360.0f;
  while (a < -180.0f)
    a += 360.0f;
  return a;
}
// A signed direction with hysteresis. At a reversal the opposite
// direction must cross the activation threshold, not the release threshold.
int axisState(float a, int prev, float on, float off)
{
  if (a >= on)
    return 1;
  if (a <= -on)
    return -1;
  if (prev == 1 && a > off)
    return 1;
  if (prev == -1 && a < -off)
    return -1;
  return 0;
}
bool pressureState(uint16_t a, bool prev)
{
  return prev ? a > FSR_RELEASE : a >= FSR_PRESS;
}
void stop(const char *reason)
{
  command = {"STOP", 0, 0, "STOP"};
  why = reason;
}
void clearGesture()
{
  driveState = turnState = 0;
  pendingGesture = false;
}
void resetFilter()
{
  filterReady = false;
  histIndex = 0;
}
void disarm(const char *reason)
{
  armed = false;
  neutralTiming = false;
  clearGesture();
  liftState = 0;
  resetFilter();
  stop(reason);
}
void lockMotion(const char *reason)
{
  masterArmed = false;
  armStage = 0;
  armTiming = false;
  serialArmPending = false;
  disarm(reason);
}
bool validData(const GloveData &d)
{
  return d.status == 1 && isfinite(d.pitch) && isfinite(d.roll) && fabsf(d.pitch) <= 180.0f && fabsf(d.roll) <= 180.0f && d.fsr1 <= 4095 && d.fsr2 <= 4095;
}
void beginCalibration(bool manual)
{
  manualCalibration = manual;
  calibrated = false;
  calibrating = true;
  calCount = 0;
  calStart = millis();
  sumP = sumR = 0;
  lockMotion("CALIBRATING - HOLD NEUTRAL");
  Serial.println("Hold palm DOWN, both FSRs released, for 1.5 seconds.");
}
void failCalibration(const char *reason)
{
  calibrating = false;
  calibrated = false;
  calError = reason;
  lockMotion(reason);
  Serial.println(reason);
}
void captureNeutral(const GloveData &d, unsigned long now)
{
  // Explicit operator calibration; allow a larger mounting offset than V3.
  // The physical palm-down position must be selected by the operator.
  if (d.fsr1 > FSR_RELEASE || d.fsr2 > FSR_RELEASE ||
      (!manualCalibration && (fabsf(d.pitch) > 45 || fabsf(d.roll) > 65)))
  {
    failCalibration("CAL REJECTED - PALM DOWN, RELEASE FSRs, SEND N");
    return;
  }
  if (calCount == 0)
  {
    calRollAnchor = d.roll;
    minP = maxP = d.pitch;
    minR = maxR = d.roll;
  }
  float rr = calRollAnchor + wrap(d.roll - calRollAnchor);
  minP = fminf(minP, d.pitch);
  maxP = fmaxf(maxP, d.pitch);
  minR = fminf(minR, rr);
  maxR = fmaxf(maxR, rr);
  sumP += d.pitch;
  sumR += rr;
  calCount++;
  if (now - calStart < CAL_TIME)
    return;
  if (calCount < 20 || maxP - minP > CAL_P_SPAN || maxR - minR > CAL_R_SPAN)
  {
    failCalibration("CAL UNSTABLE - HOLD PALM DOWN AND SEND N");
    return;
  }
  calibrating = false;
  neutralP = sumP / calCount;
  neutralR = wrap(sumR / calCount);
  calibrated = true;
  fsr1Active = fsr2Active = false;
  lockMotion("NEUTRAL CALIBRATED - HOLD NEUTRAL THEN ARM");
  Serial.printf("NEUTRAL SAVED | Pitch offset: %.1f | Roll offset: %.1f\n", neutralP, neutralR);
}
float median3(float a, float b, float c)
{
  return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}
void updateFilter(float p, float r, unsigned long now)
{
  if (!filterReady)
  {
    for (int i = 0; i < 3; ++i)
    {
      pHistory[i] = p;
      rHistory[i] = r;
    }
    pRel = p;
    rRel = r;
    filterAt = now;
    filterReady = true;
    histIndex = 0;
    return;
  }
  pHistory[histIndex] = p;
  rHistory[histIndex] = r;
  histIndex = (histIndex + 1) % 3;
  float medP = median3(pHistory[0], pHistory[1], pHistory[2]);
  // Unwrap around the current estimate before taking the median.
  float medR = rRel + median3(wrap(rHistory[0] - rRel), wrap(rHistory[1] - rRel), wrap(rHistory[2] - rRel));
  float dt = clampF((float)(now - filterAt), 1.0f, 120.0f);
  float alpha = dt / (FILTER_TAU_MS + dt);
  pRel += alpha * (medP - pRel);
  rRel = wrap(rRel + alpha * wrap(medR - rRel));
  filterAt = now;
}
struct Direction
{
  int drive, turn;
};
Direction interpret(float p, float r);
bool sameDirection(Direction a, Direction b);
bool isStop(Direction d);
float steeringAngle(float p, float r, int drive)
{
  // Preserve cross-coupling observed in the nine original gestures.
  float center = 0;
  if (drive > 0)
    center = 11.6f * clampF(p / 70.7f, 0, 1);
  if (drive < 0)
    center = -4.4f * clampF(-p / 42.3f, 0, 1);
  float s = r - center;
  return drive < 0 ? -s : s;
}
float turnOn(int d) { return d > 0 ? FWD_TURN_ON : d < 0 ? REV_TURN_ON
                                                         : TURN_ON; }
float turnOff(int d) { return d > 0 ? FWD_TURN_OFF : d < 0 ? REV_TURN_OFF
                                                           : TURN_OFF; }
Direction interpret(float p, float r)
{
  int d = axisState(p, driveState, DRIVE_ON, DRIVE_OFF);
  int t = axisState(steeringAngle(p, r, d), d == driveState ? turnState : 0, turnOn(d), turnOff(d));
  return {d, t};
}
bool sameDirection(Direction a, Direction b) { return a.drive == b.drive && a.turn == b.turn; }
bool isStop(Direction d) { return d.drive == 0 && d.turn == 0; }
// Pure mapping; physical output is applied separately by serviceMotors().
// Backward-left means the rear travels toward the left, not nose-left yaw.
void calculateDrive(float p, float r)
{
  steer = steeringAngle(p, r, driveState);
  if (driveState == 0 && turnState == 0)
  {
    stop("NEUTRAL");
    return;
  }
  why = "DRIVE INTENT";
  if (driveState == 0)
  {
    command = turnState > 0 ? Command{"ROTATE LEFT", -FULL_POWER, FULL_POWER, "STOP"}
                            : Command{"ROTATE RIGHT", FULL_POWER, -FULL_POWER, "STOP"};
    return;
  }
  // Combined gestures: inner side OFF, outer side full power. No PWM.
  int left = turnState > 0 ? 0 : driveState * FULL_POWER;
  int right = turnState < 0 ? 0 : driveState * FULL_POWER;
  const char *name;
  if (driveState > 0)
    name = turnState > 0 ? "FORWARD LEFT" : turnState < 0 ? "FORWARD RIGHT"
                                                          : "FORWARD";
  else
    name = turnState > 0 ? "BACKWARD LEFT" : turnState < 0 ? "BACKWARD RIGHT"
                                                           : "BACKWARD";
  command = {name, left, right, "STOP"};
}

void confirmDrive(unsigned long now)
{
  Direction current = {driveState, turnState};
  Direction filtered = interpret(pRel, rRel);
  Direction raw = interpret(rawP, rawR);
  // Stop immediately on neutral or actual loss/reversal of the primary axis.
  // A single new direction must never be accepted from a transient.
  if (isStop(raw) || isStop(filtered))
  {
    clearGesture();
    stop("NEUTRAL");
    return;
  }
  if ((current.drive != 0 && raw.drive != current.drive) ||
      (current.drive == 0 && current.turn != 0 && raw.drive == 0 && raw.turn != current.turn))
  {
    clearGesture();
    stop("RELEASE / REVERSAL");
    return;
  }
  if (sameDirection(filtered, current) && strcmp(command.name, "STOP") != 0)
  {
    pendingGesture = false;
    calculateDrive(pRel, rRel);
    return;
  }
  // Do not preserve an obsolete movement while deciding a new direction.
  if (!sameDirection(filtered, raw))
  {
    pendingGesture = false;
    stop("FILTERING GESTURE");
    return;
  }
  if (!pendingGesture || pendingDrive != filtered.drive || pendingTurn != filtered.turn ||
      now - pendingLast > MAX_CONFIRM_GAP)
  {
    pendingGesture = true;
    pendingDrive = filtered.drive;
    pendingTurn = filtered.turn;
    pendingSince = now;
  }
  pendingLast = now;
  if (now - pendingSince < GESTURE_HOLD)
  {
    stop("CONFIRMING GESTURE");
    return;
  }
  driveState = pendingDrive;
  turnState = pendingTurn;
  pendingGesture = false;
  calculateDrive(pRel, rRel);
}
// Explicit arm handshake: neutral -> both FSRs held -> release -> neutral.
// No motor output is allowed during the handshake. Both FSRs always stop motion.
void serviceArming(const GloveData &d, unsigned long now)
{
  bool released = d.fsr1 <= FSR_RELEASE && d.fsr2 <= FSR_RELEASE;
  bool both = d.fsr1 >= FSR_PRESS && d.fsr2 >= FSR_PRESS;
  bool neutral = released && fabsf(rawP) <= DRIVE_OFF && fabsf(rawR) <= TURN_OFF && fabsf(pRel) <= DRIVE_OFF && fabsf(rRel) <= TURN_OFF;
  if (armStage == 0 || armStage == 3)
  {
    if (!neutral)
    {
      armTiming = false;
      if (armStage == 3 && serialArmPending)
      {
        armStage = 0;
        serialArmPending = false;
      }
    }
    else if (!armTiming)
    {
      armTiming = true;
      armSince = now;
    }
    else if (now - armSince >= NEUTRAL_HOLD)
    {
      armTiming = false;
      if (armStage == 0)
        armStage = 1;
      else
      {
        masterArmed = true;
        armed = true;
        armStage = 0;
        serialArmPending = false;
        clearGesture();
        liftState = 0;
      }
    }
  }
  else if (armStage == 1)
  {
    if (both)
    {
      armStage = 2;
      armSince = now;
    }
  }
  else if (armStage == 2)
  {
    if (!both)
      armStage = 1;
    else if (now - armSince >= ARM_HOLD)
    {
      armStage = 3;
      armTiming = false;
    }
  }
  stop(masterArmed ? "ARMED - READY" : armStage == 0 ? "HOLD NEUTRAL TO START ARM"
                                   : armStage == 1   ? "SEND A OR HOLD BOTH FSRs TO ARM"
                                   : armStage == 2   ? "KEEP BOTH FSRs PRESSED"
                                                     : "RELEASE BOTH FSRs AND RETURN TO NEUTRAL");
}

void processData(const GloveData &d, unsigned long now)
{
  if (!validData(d))
  {
    if (calibrating)
      calError = "CAL INTERRUPTED - SEND N";
    calibrating = false;
    prepStarted = false;
    lockMotion("INVALID SENSOR");
    return;
  }
  if (calibrating)
  {
    captureNeutral(d, now);
    return;
  }
  if (!calibrated)
  {
    if (autoCalPending)
    {
      if (!prepStarted)
      {
        prepStarted = true;
        prepSince = now;
      }
      if (now - prepSince >= STARTUP_PREP)
      {
        autoCalPending = false;
        beginCalibration(false);
      }
      else
        stop("STARTUP - HOLD PALM DOWN FOR CALIBRATION");
    }
    else
      stop(calError);
    return;
  }
  rawP = d.pitch - neutralP;
  rawR = wrap(d.roll - neutralR);
  updateFilter(rawP, rawR, now);
  fsr1Active = pressureState(d.fsr1, fsr1Active);
  fsr2Active = pressureState(d.fsr2, fsr2Active);
  if (!masterArmed)
  {
    serviceArming(d, now);
    return;
  }
  if (fsr1Active && fsr2Active)
  {
    lockMotion("BOTH FSRs - STOP ALL");
    return;
  }
  if (!armed)
  {
    bool neutral = fabsf(pRel) <= DRIVE_OFF && fabsf(rRel) <= TURN_OFF && fabsf(rawP) <= DRIVE_OFF && fabsf(rawR) <= TURN_OFF && d.fsr1 <= FSR_RELEASE && d.fsr2 <= FSR_RELEASE;
    if (!neutral)
      neutralTiming = false;
    else if (!neutralTiming)
    {
      neutralTiming = true;
      neutralSince = now;
    }
    else if (now - neutralSince >= NEUTRAL_HOLD)
    {
      armed = true;
      neutralTiming = false;
    }
    stop(armed ? "NEUTRAL - READY" : "RETURN TO NEUTRAL TO ARM");
    return;
  }
  int requestedLift = fsr1Active ? 1 : fsr2Active ? -1
                                                  : 0;
  if (liftState != 0 && requestedLift != liftState)
  {
    disarm("LIFT RELEASE/CHANGE - RETURN TO NEUTRAL");
    return;
  }
  if (requestedLift != 0)
  {
    liftState = requestedLift;
    clearGesture();
    command = requestedLift > 0 ? Command{"LIFT UP", 0, 0, "UP"} : Command{"LIFT DOWN", 0, 0, "DOWN"};
    why = "LIFT INTENT";
    return;
  }
  // Reject extreme or flipped orientations for driving preview.
  if (fabsf(rawP) > 110.0f || fabsf(rawR) > 85.0f ||
      fabsf(pRel) > 110.0f || fabsf(rRel) > 85.0f)
  {
    disarm("OUTSIDE DRIVING RANGE - RETURN TO NEUTRAL");
    return;
  }
  confirmDrive(now);
}

// Output layer. L298N enables are digital HIGH/LOW, exactly as in manual test.
// BTS7960 lift uses the polarity verified with the replacement driver.
void stopHardware(unsigned long now)
{
  if (actualLeft || actualRight || actualLift)
    motorStoppedAt = now;
  digitalWrite(REN, LOW);
  digitalWrite(LEN, LOW);
  digitalWrite(RPWM, LOW);
  digitalWrite(LPWM, LOW);
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  actualLeft = actualRight = actualLift = 0;
}
void setDrive(int left, int right)
{
  // Disable a channel before changing its polarity or going to zero.
  if (((left > 0) - (left < 0)) != ((actualLeft > 0) - (actualLeft < 0)))
    digitalWrite(ENA, LOW);
  if (((right > 0) - (right < 0)) != ((actualRight > 0) - (actualRight < 0)))
    digitalWrite(ENB, LOW);
  digitalWrite(IN1, left > 0 ? HIGH : LOW);
  digitalWrite(IN2, left < 0 ? HIGH : LOW);
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);
  digitalWrite(ENA, left != 0 ? HIGH : LOW);
  digitalWrite(ENB, right != 0 ? HIGH : LOW);
  actualLeft = left;
  actualRight = right;
}
void updateToF()
{
#if USE_TOF
  if (tofReady && tof.isRangeComplete())
  {
    uint16_t mm = tof.readRangeResult();
    tofValid = tof.readRangeStatus() == 0 && mm > 0 && mm <= 600;
    if (tofValid)
    {
      distanceMM = mm;
      tofAt = millis();
      if (mm <= 80)
        tofBlocked = true;
      else if (mm >= 100)
        tofBlocked = false;
    }
  }
#endif
}
const char *liftBlock(int direction, unsigned long now)
{
  (void)now;
  if (!LIFT_ENABLED)
    return "LIFT DISABLED - VERIFY LIMIT SWITCHES";
  // NC switches: LOW=closed/free, HIGH=pressed/open. External pull-ups mandatory.
  if (direction > 0 && digitalRead(UPPER_LIMIT) == HIGH)
    return "UPPER LIMIT OPEN";
  if (direction < 0 && digitalRead(LOWER_LIMIT) == HIGH)
    return "LOWER LIMIT OPEN";
#if USE_TOF
  if (direction > 0 && (!tofReady || !tofValid || now - tofAt > 120 || tofBlocked))
    return "TOF UP BLOCKED";
#endif
  return nullptr;
}
void serviceMotors(unsigned long now)
{
  hardwareStatus = "STOP";
  if (received && now - latest.receivedAt > TIMEOUT)
  {
    lockMotion("NO SIGNAL");
    stopHardware(now);
    return;
  }
  if (!masterArmed || !armed || !calibrated || !received || !validData(latest.data))
  {
    stopHardware(now);
    return;
  }
  int lift = strcmp(command.lift, "UP") == 0 ? 1 : strcmp(command.lift, "DOWN") == 0 ? -1
                                                                                     : 0;
  if (actualLift && now - liftStartedAt >= LIFT_MAX_MS)
  {
    stopHardware(now);
    disarm("LIFT PULSE COMPLETE - RELEASE AND RETURN TO NEUTRAL");
    Serial.println("LIFT PULSE COMPLETE");
    return;
  }
  if (lift)
  {
    const char *reason = liftBlock(lift, now);
    if (reason)
    {
      stopHardware(now);
      disarm(reason);
      hardwareStatus = reason;
      Serial.printf("LIFT BLOCKED: %s\n", reason);
      return;
    }
    if (actualLeft || actualRight || (actualLift && actualLift != lift))
    {
      stopHardware(now);
      return;
    }
    if (!actualLift)
    {
      if (now - motorStoppedAt < MOTOR_PAUSE_MS)
        return;
      digitalWrite(RPWM, lift < 0 ? HIGH : LOW); // DOWN
      digitalWrite(LPWM, lift > 0 ? HIGH : LOW); // UP
      liftStartedAt = now;
      digitalWrite(REN, HIGH);
      digitalWrite(LEN, HIGH);
      actualLift = lift;
      Serial.println(lift > 0 ? "LIFT UP - PULSE" : "LIFT DOWN - PULSE");
    }
    hardwareStatus = lift > 0 ? "LIFT UP" : "LIFT DOWN";
    return;
  }
  int left = command.left, right = command.right;
  if (!left && !right)
  {
    stopHardware(now);
    return;
  }
  if (actualLift || actualLeft * left < 0 || actualRight * right < 0)
  {
    stopHardware(now);
    return;
  }
  if (!actualLeft && !actualRight && now - motorStoppedAt < MOTOR_PAUSE_MS)
    return;
  setDrive(left, right);
  hardwareStatus = "DRIVING";
}

void setup()
{
  disableMotorOutputs();
  pinMode(UPPER_LIMIT, INPUT);
  pinMode(LOWER_LIMIT, INPUT);
  stopHardware(millis());
  Serial.begin(115200);
#if USE_TOF
  Wire.begin(4, 17);
  Wire.setTimeOut(20);
  tofReady = tof.begin() && tof.startRangeContinuous(30);
  if (!tofReady)
    Serial.println("TOF ERROR - UP BLOCKED");
#else
  Serial.println("COMMISSIONING: ToF disabled; NC limit switches required");
#endif
  delay(500);
  Serial.println("=== FORKLIFT FIXED SPEED V6 ===");
  Serial.printf("Lift enabled: %s\n", LIFT_ENABLED ? "YES - NC SWITCHES REQUIRED" : "NO - VERIFY LIMIT SWITCHES FIRST");
  Serial.println("MOTORS DISARMED AT STARTUP");
  startRadio(FORKLIFT_MAC);
  packetQueue = xQueueCreate(1, sizeof(ReceivedPacket));
  if (!packetQueue)
  {
    Serial.println("ERROR: receive queue allocation");
    while (true)
      delay(1000);
  }
  check(esp_now_register_recv_cb(onReceive), "Register receive callback");
  Serial.print("Expected glove: ");
  printMAC(GLOVE_MAC);
  Serial.println();
  Serial.println("ESP-NOW READY | Hold palm down for automatic calibration");
  Serial.println("N = recalibrate; A = arm at neutral; S = stop/disarm");
}

void loop()
{
  unsigned long now = millis();
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == 'N' || c == 'n')
    {
      if (received && now - latest.receivedAt <= TIMEOUT && validData(latest.data))
      {
        autoCalPending = false;
        beginCalibration(true);
        stopHardware(now);
      }
      else
        Serial.println("Cannot calibrate: no fresh valid sensor data");
    }
    else if (c == 'A' || c == 'a')
    {
      // Explicit bench arming, independent of FSR presses, never automatic.
      if (!masterArmed && calibrated && !calibrating && filterReady &&
          received && now - latest.receivedAt <= TIMEOUT && validData(latest.data) &&
          latest.data.fsr1 <= FSR_RELEASE && latest.data.fsr2 <= FSR_RELEASE &&
          fabsf(latest.data.pitch - neutralP) <= DRIVE_OFF &&
          fabsf(wrap(latest.data.roll - neutralR)) <= TURN_OFF &&
          fabsf(pRel) <= DRIVE_OFF && fabsf(rRel) <= TURN_OFF)
      {
        armStage = 3;
        armTiming = false;
        serialArmPending = true;
        stop("ARM REQUEST - HOLD NEUTRAL");
        Serial.println("ARM REQUEST ACCEPTED - HOLD NEUTRAL");
      }
      else
        Serial.println("A REJECTED - NEED CALIBRATED NEUTRAL AND FRESH SIGNAL");
    }
    else if (c == 'S' || c == 's')
    {
      calibrated = calibrating = false;
      autoCalPending = false;
      calError = "MANUAL STOP - SEND N TO REARM";
      lockMotion(calError);
      stopHardware(now);
    }
  }
  ReceivedPacket packet;
  if (xQueueReceive(packetQueue, &packet, 0) == pdTRUE)
  {
    const char *reason = nullptr;
    if (memcmp(packet.mac, GLOVE_MAC, 6) != 0)
      reason = "WRONG SENDER MAC";
    else if (packet.length != sizeof(GloveData))
      reason = "WRONG PACKET SIZE";
    else if (packet.data.magic != MAGIC)
      reason = "WRONG PROTOCOL";
    if (reason)
    {
      rejected++;
      if (rejected == 1 || millis() - lastRejectPrint >= 1000)
      {
        lastRejectPrint = millis();
        Serial.printf("REJECTED | %s\n", reason);
      }
    }
    else
    {
      uint32_t seq = packet.data.sequence;
      if (!haveSequence || seq != previousSequence)
      {
        if (haveSequence && (int32_t)(seq - previousSequence) < 0)
        {
          calibrated = calibrating = false;
          autoCalPending = true;
          prepStarted = false;
          calError = "GLOVE RESTARTED - HOLD NEUTRAL";
          lockMotion(calError);
          stopHardware(millis());
        }
        if (received && packet.receivedAt - latest.receivedAt > TIMEOUT)
        {
          if (calibrating)
            calError = "CAL INTERRUPTED - SEND N";
          calibrating = false;
          prepStarted = false;
          lockMotion("LINK GAP - REARM");
          stopHardware(millis());
        }
        previousSequence = seq;
        haveSequence = true;
        latest = packet;
        received = true;
        accepted++;
        now = millis();
        if (now - latest.receivedAt <= TIMEOUT)
          processData(latest.data, now);
      }
    }
  }
  now = millis();
  if (!received || now - latest.receivedAt > TIMEOUT)
  {
    if (calibrating)
      calError = "CAL INTERRUPTED - SEND N";
    calibrating = false;
    prepStarted = false;
    lockMotion("NO SIGNAL");
  }
  // Stop or enforce the lift timeout before accessing the optional I2C sensor.
  serviceMotors(now);
  updateToF();
  now = millis();
  serviceMotors(now);
  if (now - lastPrint >= 250)
  {
    lastPrint = now;
    if (!received || now - latest.receivedAt > TIMEOUT)
    {
      Serial.println("NO SIGNAL | Pitch: -- | Roll: -- | Interpretation: STOP");
    }
    else
    {
      const GloveData &d = latest.data;
      if (!validData(d))
      {
        Serial.printf("CONNECTED | Pitch: -- | Roll: -- | Interpretation: STOP | Sensor: %s\n", d.status == 1 ? "INVALID VALUES" : sensorStatus(d.status));
      }
      else if (!calibrated || !filterReady)
      {
        Serial.printf("CONNECTED | Raw P: %.1f | Raw R: %.1f | Interpretation: STOP | FSR1: %u FSR2: %u | %s\n", d.pitch, d.roll, (unsigned)d.fsr1, (unsigned)d.fsr2, why);
      }
      else
      {
        // Display zero in the neutral dead zone, not a false claim of exact angles.
        bool zero = !fsr1Active && !fsr2Active && fabsf(rawP) <= DRIVE_OFF && fabsf(rawR) <= TURN_OFF &&
                    fabsf(pRel) <= DRIVE_OFF && fabsf(rRel) <= TURN_OFF;
        Serial.printf("Pitch: %.1f | Roll: %.1f | Interpretation: %s | FSR1: %u | FSR2: %u",
                      zero ? 0.0f : pRel, zero ? 0.0f : rRel, command.name, (unsigned)d.fsr1, (unsigned)d.fsr2);
        Serial.printf(" | Actual L:%d R:%d Lift:%s | %s | Upper:%s Lower:%s", actualLeft, actualRight, actualLift > 0 ? "UP" : actualLift < 0 ? "DOWN"
                                                                                                                                              : "STOP",
                      hardwareStatus, digitalRead(UPPER_LIMIT) == HIGH ? "OPEN" : "FREE", digitalRead(LOWER_LIMIT) == HIGH ? "OPEN" : "FREE");
        if (strcmp(why, "DRIVE INTENT") != 0 && strcmp(why, "NEUTRAL") != 0)
          Serial.printf(" | %s", why);
        Serial.println();
      }
    }
  }
  delay(5);
}
