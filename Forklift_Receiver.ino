// Forklift_Final.ino  -  FORKLIFT ESP32 (runs from the forklift battery)
// Obeys commands from Glove_Final.ino over ESP-NOW.
// Limit switches: upper on GPIO34, lower on GPIO35 (NC switch, COM to GND, pull-up to 3.3 V).
// LED on GPIO13 (through a 220 ohm resistor to GND) lights while a limit switch is pressed.
// Buzzer on GPIO23 through an NPN transistor (active 5 V buzzer).
// Board: ESP32 Dev Module. Upload with the battery OFF and VIN disconnected,
// then unplug USB before powering from the battery.
//
// Safety built in:
//   - All motor pins start LOW before the radio starts.
//   - No valid glove packet for 250 ms -> everything stops.
//   - After a lost link or a restart, the forklift waits until the glove has
//     been switched OFF and ON again (the glove does the OFF for you).
//   - 100 ms pause with all outputs off between any two different moves.
//   - Wheels and lift never run together.
//   - Upper switch pressed -> LIFT UP blocked (LIFT DOWN still allowed), and the reverse.
//   - A broken or unplugged switch wire reads as pressed, so it blocks that direction.
//   - LED is on while either switch is pressed.
//   - Buzzer: one 0.5 s beep when a switch is first pressed, then beep-beep
//     for as long as you keep asking the lift to go past that switch.
//   - Lift runs at LIFT_SPEED_PERCENT (60 %) using PWM; wheels stay full speed.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

const uint8_t GLOVE_MAC[6] = {0xC8, 0x85, 0x41, 0xE2, 0xD9, 0xE4};
const uint8_t FORKLIFT_MAC[6] = {0x24, 0x62, 0xAB, 0xEF, 0xDF, 0xC8};
const uint8_t CHANNEL = 1;

// L298N (wheels) and BTS7960 (lift) pins, unchanged from the bench sketch
const int ENA = 32, IN1 = 21, IN2 = 22, ENB = 33, IN3 = 18, IN4 = 19;
const int RPWM = 25, LPWM = 26, REN = 27, LEN = 14;

// Limit switches (input-only pins, external pull-ups) and LED
const int UPPER_LIMIT = 34, LOWER_LIMIT = 35;
const int STATUS_LED = 13;
const int BUZZER = 23;
const bool BUZZER_ACTIVE_HIGH = true; // true for the NPN transistor circuit; false only for a low-trigger module

// Lift speed: 0-100 %. 100 = full speed (the old behaviour). Lower = slower.
// If the lift hums but does not move, the value is too low for the load: raise it.
const int LIFT_SPEED_PERCENT = 60;
const int LIFT_PWM_FREQ = 5000, LIFT_PWM_BITS = 8; // 8 bits = duty 0..255

const uint32_t WATCHDOG_MS = 250, PAUSE_MS = 100, FEEDBACK_MS = 200;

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

const uint32_t MAGIC_CMD = 0x47465733;
const uint32_t MAGIC_FB = 0x46465733;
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

struct Motion
{
  int8_t left, right, lift;
}; // +1 forward/up, -1 reverse/down, 0 off

// Left group, right group, lift for each command
const Motion MOTION[CMD_COUNT] = {
    {0, 0, 0},   // STOP
    {1, 1, 0},   // FORWARD
    {-1, -1, 0}, // BACKWARD
    {-1, 1, 0},  // ROTATE LEFT
    {1, -1, 0},  // ROTATE RIGHT
    {0, 1, 0},   // FORWARD LEFT
    {1, 0, 0},   // FORWARD RIGHT
    {0, -1, 0},  // BACKWARD LEFT
    {-1, 0, 0},  // BACKWARD RIGHT
    {0, 0, 1},   // LIFT UP
    {0, 0, -1},  // LIFT DOWN
};

const char *cmdName(uint8_t c)
{
  static const char *n[] = {"STOP", "FORWARD", "BACKWARD", "ROTATE LEFT", "ROTATE RIGHT",
                            "FORWARD LEFT", "FORWARD RIGHT", "BACKWARD LEFT", "BACKWARD RIGHT",
                            "LIFT UP", "LIFT DOWN"};
  return c < CMD_COUNT ? n[c] : "?";
}

// ---------- Motor outputs ----------
void setWheel(int en, int a, int b, int dir)
{
  if (dir > 0)
  {
    digitalWrite(a, HIGH);
    digitalWrite(b, LOW);
    digitalWrite(en, HIGH);
  }
  else if (dir < 0)
  {
    digitalWrite(a, LOW);
    digitalWrite(b, HIGH);
    digitalWrite(en, HIGH);
  }
  else
  {
    digitalWrite(en, LOW);
    digitalWrite(a, LOW);
    digitalWrite(b, LOW);
  }
}

// Lift speed uses PWM on RPWM/LPWM (the wheels stay full on/off).
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void liftPwmBegin()
{
  ledcAttach(RPWM, LIFT_PWM_FREQ, LIFT_PWM_BITS);
  ledcAttach(LPWM, LIFT_PWM_FREQ, LIFT_PWM_BITS);
}
void liftPwm(int pin, int duty) { ledcWrite(pin, duty); }
#else
void liftPwmBegin()
{
  ledcSetup(0, LIFT_PWM_FREQ, LIFT_PWM_BITS);
  ledcAttachPin(RPWM, 0);
  ledcSetup(1, LIFT_PWM_FREQ, LIFT_PWM_BITS);
  ledcAttachPin(LPWM, 1);
}
void liftPwm(int pin, int duty) { ledcWrite(pin == RPWM ? 0 : 1, duty); }
#endif

void setLift(int dir)
{
  digitalWrite(REN, LOW);
  digitalWrite(LEN, LOW); // disable before changing direction
  liftPwm(RPWM, 0);
  liftPwm(LPWM, 0);
  if (dir == 0)
    return;
  const int duty = constrain(LIFT_SPEED_PERCENT, 0, 100) * 255 / 100;
  if (dir > 0)
    liftPwm(LPWM, duty); // UP   (tested polarity: LPWM active)
  else
    liftPwm(RPWM, duty); // DOWN (tested polarity: RPWM active)
  digitalWrite(REN, HIGH);
  digitalWrite(LEN, HIGH);
}

void applyMotion(uint8_t c)
{
  const Motion &m = MOTION[c];
  setWheel(ENA, IN1, IN2, m.left);
  setWheel(ENB, IN3, IN4, m.right);
  setLift(m.lift);
}

// ---------- Radio ----------
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool rxNew = false;
CommandPacket rxPacket;

bool validPacket(const CommandPacket &p)
{
  return p.magic == MAGIC_CMD && p.version == VERSION && p.bootId != 0 &&
         p.enabled <= 1 && p.cmd < CMD_COUNT &&
         isfinite(p.pitch) && isfinite(p.roll) && fabsf(p.pitch) <= 360 && fabsf(p.roll) <= 360 &&
         p.fsr1 <= 4095 && p.fsr2 <= 4095;
}

void handlePacket(const uint8_t *mac, const uint8_t *data, int len)
{
  if (len != (int)sizeof(CommandPacket) || memcmp(mac, GLOVE_MAC, 6) != 0)
    return;
  CommandPacket p;
  memcpy(&p, data, sizeof(p));
  if (!validPacket(p))
    return;
  portENTER_CRITICAL(&rxMux);
  rxPacket = p;
  rxNew = true;
  portEXIT_CRITICAL(&rxMux);
}

#if ESP_IDF_VERSION_MAJOR >= 5
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handlePacket(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handlePacket(mac, data, len); }
#endif

bool startRadio()
{
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  uint8_t mac[6];
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("This board MAC %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (memcmp(mac, FORKLIFT_MAC, 6) != 0)
    Serial.println("WARNING | This is not the forklift MAC in the code. Wrong board?");
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  if (esp_now_init() != ESP_OK)
    return false;
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, GLOVE_MAC, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// ---------- State ----------
bool radioOk = false, linkUp = false, seenOff = false;
uint32_t sessionBoot = 0, lastSeq = 0, lastPacketAt = 0, gloveSeq = 0;
uint8_t target = STOP, applied = STOP, state = FK_OFF;
uint32_t pauseUntil = 0, lastFeedback = 0, fbSeq = 0;
bool upperHit = false, lowerHit = false, liftBlocked = false;
uint32_t beepUntil = 0;

void setBuzzer(bool on) { digitalWrite(BUZZER, (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW); }

void sendFeedback()
{
  FeedbackPacket f;
  f.magic = MAGIC_FB;
  f.version = VERSION;
  f.seq = ++fbSeq;
  f.gloveSeq = gloveSeq;
  f.applied = applied;
  f.state = state;
  f.left = MOTION[applied].left * 255;
  f.right = MOTION[applied].right * 255;
  f.lift = MOTION[applied].lift;
  f.limits = (upperHit ? 1 : 0) | (lowerHit ? 2 : 0) | (liftBlocked ? 4 : 0);
  esp_now_send(GLOVE_MAC, (const uint8_t *)&f, sizeof(f));
}

void setup()
{
  // Motor pins safe first
  const int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4, RPWM, LPWM, REN, LEN};
  for (int p : pins)
  {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  liftPwmBegin();
  liftPwm(RPWM, 0);
  liftPwm(LPWM, 0);
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);
  pinMode(BUZZER, OUTPUT);
  setBuzzer(false);
  pinMode(UPPER_LIMIT, INPUT); // GPIO34/35 have no internal pull-ups: the external resistors do this
  pinMode(LOWER_LIMIT, INPUT);
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== FORKLIFT FINAL | Limit switches on 34 (upper) and 35 (lower) ===");
  radioOk = startRadio();
  Serial.println(radioOk ? "FORKLIFT READY | Motors OFF. Waiting for the glove." : "ERROR | ESP-NOW setup failed. Motors stay OFF.");
}

void loop()
{
  uint32_t now = millis();
  if (!radioOk)
  {
    applyMotion(STOP);
    delay(100);
    return;
  }

  if (rxNew)
  {
    CommandPacket p;
    portENTER_CRITICAL(&rxMux);
    p = rxPacket;
    rxNew = false;
    portEXIT_CRITICAL(&rxMux);
    bool accept = true;
    if (p.bootId != sessionBoot)
    { // glove restarted: new session, must see OFF first
      sessionBoot = p.bootId;
      seenOff = false;
    }
    else if ((int32_t)(p.seq - lastSeq) <= 0)
    {
      accept = false; // old or repeated packet
    }
    if (accept)
    {
      lastSeq = p.seq;
      gloveSeq = p.seq;
      lastPacketAt = now;
      if (!linkUp)
      {
        linkUp = true;
        Serial.println("LINK UP | Glove heard.");
      }
      if (!p.enabled)
      {
        seenOff = true;
        target = STOP;
        state = FK_OFF;
      }
      else if (!seenOff)
      {
        target = STOP;
        state = FK_NEEDS_RESTART;
      }
      else
      {
        target = p.cmd;
        state = FK_OBEYING;
      }
    }
  }

  // Watchdog: no fresh valid packet -> stop, and require OFF then ON again
  if (linkUp && now - lastPacketAt > WATCHDOG_MS)
  {
    linkUp = false;
    seenOff = false;
    target = STOP;
    state = FK_NEEDS_RESTART;
    Serial.println("LINK LOST | No glove packets for 250 ms. Everything stopped.");
  }

  // Limit switches: HIGH = pressed (or wire broken). Checked every loop, even without packets.
  bool up = digitalRead(UPPER_LIMIT) == HIGH, low = digitalRead(LOWER_LIMIT) == HIGH;
  if (up != upperHit)
  {
    upperHit = up;
    Serial.println(up ? "UPPER LIMIT | Pressed. Lift up blocked." : "UPPER LIMIT | Released.");
    if (up)
      beepUntil = now + 500;
  }
  if (low != lowerHit)
  {
    lowerHit = low;
    Serial.println(low ? "LOWER LIMIT | Pressed. Lift down blocked." : "LOWER LIMIT | Released.");
    if (low)
      beepUntil = now + 500;
  }
  uint8_t want = target;
  liftBlocked = (MOTION[want].lift > 0 && upperHit) || (MOTION[want].lift < 0 && lowerHit);
  if (liftBlocked)
    want = STOP;

  digitalWrite(STATUS_LED, (upperHit || lowerHit) ? HIGH : LOW);
  setBuzzer((int32_t)(beepUntil - now) > 0 || (liftBlocked && (now / 150) % 2 == 0));

  // Apply with a 100 ms all-off pause between different moves
  if (want != applied)
  {
    if (applied != STOP)
    {
      applyMotion(STOP);
      Serial.printf("APPLIED | STOP (was %s)\n", cmdName(applied));
      applied = STOP;
      pauseUntil = now + PAUSE_MS;
      sendFeedback();
      lastFeedback = now;
    }
    if (applied == STOP && want != STOP)
    {
      if ((int32_t)(now - pauseUntil) >= 0)
      {
        applyMotion(want);
        applied = want;
        Serial.printf("APPLIED | %s\n", cmdName(applied));
        sendFeedback();
        lastFeedback = now;
      }
      else if (state == FK_OBEYING)
      {
        state = FK_PAUSE;
      }
    }
  }
  else if (state == FK_PAUSE)
  {
    state = FK_OBEYING;
  }

  if (now - lastFeedback >= FEEDBACK_MS)
  {
    lastFeedback = now;
    sendFeedback();
  }
}
