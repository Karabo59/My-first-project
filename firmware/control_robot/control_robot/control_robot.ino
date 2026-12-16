// Robot side of the delay-robust control loop.
//
//  PC  --UDP command (duty, send time)-->  ESP32  -> motors
//  PC  <--UDP feedback (speeds, echo)----  ESP32  <- wheel sensors
//
// Before uploading, change the three lines marked CHANGE THESE.
// After upload, open the Serial Monitor (115200) and note the IP address it prints.
// Put the wheels OFF THE GROUND for the first tests.

#include <WiFi.h>
#include <WiFiUdp.h>
#include "secrets.h"

// ======== CHANGE THESE ========

const int   SLOTS     = 20;          // slots on each encoder disc
// ==============================

const uint16_t UDP_PORT = 4210;

// ---- motor driver pins (same as step_test) ----
const int ENA = 25, IN1 = 26, IN2 = 27;   // left motor
const int ENB = 33, IN3 = 18, IN4 = 19;   // right motor
// ---- speed sensor pins ----
const int LEFT_PIN = 34, RIGHT_PIN = 35;

// ---- PWM ----
const int PWM_FREQ = 2000;
const int PWM_BITS = 8;
const int DUTY_MAX = 204;                 // 80% cap

// ---- timing ----
const unsigned long FAILSAFE_MS = 250;    // no command for this long -> motors stop
const unsigned long FEEDBACK_MS = 20;     // feedback rate: 50 Hz

// ---- pulse filter (identical to pulse_count.ino / step_test.ino) ----
const uint32_t MIN_GAP_US = 2000;
const uint32_t IDLE_US    = 250000;
const uint32_t FRAC_PCT   = 50;

const int NST = 5;                         // speed uses the last 5 pulses = 4 intervals

struct Chan {
  volatile uint32_t count;
  volatile uint32_t lastUs;
  volatile uint32_t refUs;
  volatile bool     started;
  volatile uint32_t stamp[NST];           // times of the last NST accepted pulses
  volatile uint8_t  idx;
};
Chan chL = {0, 0, 0, false, {0}, 0};
Chan chR = {0, 0, 0, false, {0}, 0};

// Interrupt code: whole-number maths only (no decimals), as the ESP32 requires.
void IRAM_ATTR onEdge(Chan &c) {
  uint32_t now = micros();
  bool accept = false;
  if (!c.started) {
    c.started = true; c.refUs = 0; accept = true;
  } else {
    uint32_t g = now - c.lastUs;
    if (g < MIN_GAP_US) return;
    if (g > IDLE_US) { c.refUs = 0; accept = true; }
    else if (c.refUs > 0 && g * 100UL < FRAC_PCT * c.refUs) return;
    else { c.refUs = g; accept = true; }
  }
  if (accept) {
    c.lastUs = now;
    c.stamp[c.idx] = now;
    c.idx = (c.idx + 1) % NST;
    c.count++;
  }
}
void IRAM_ATTR isrL() { onEdge(chL); }
void IRAM_ATTR isrR() { onEdge(chR); }

// Wheel speed in RPM from the last 5 accepted pulses (4 intervals).
// More pulses = smaller jumps when one pulse is extra or missing.
// If the wheel is slowing or stopped, the time since the last pulse is used,
// so the reading falls smoothly to zero.
float rpmFrom(Chan &c) {
  uint32_t oldest, newest, cnt;
  noInterrupts();
  cnt = c.count;
  oldest = c.stamp[c.idx];                       // idx points at the oldest stamp
  newest = c.stamp[(c.idx + NST - 1) % NST];
  interrupts();
  if (cnt < (uint32_t)NST) return 0.0f;
  uint32_t now = micros();
  uint32_t sinceLast = now - newest;
  if (sinceLast > IDLE_US) return 0.0f;
  uint32_t span = newest - oldest;
  if (span > 1000000UL) return 0.0f;             // stale stamps from before a stop
  float interval = span / (float)(NST - 1);
  if ((float)sinceLast > interval) interval = (float)sinceLast;
  if (interval < 1.0f) return 0.0f;
  return 60.0e6f / ((float)SLOTS * interval);
}

// ---- motors ----
void pwmSetup(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(channel, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}
void pwmWrite(int pin, int channel, int duty) {
  if (duty > DUTY_MAX) duty = DUTY_MAX;
  if (duty < 0) duty = 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}
void setBoth(int duty) {                         // forward only
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  pwmWrite(ENA, 0, duty);
  pwmWrite(ENB, 1, duty);
  if (duty == 0) { digitalWrite(IN1, LOW); digitalWrite(IN3, LOW); }
}

// ---- network ----
WiFiUDP udp;
bool     haveCmd = false;
uint32_t lastSeq = 0;
double   lastTpc = 0.0;                          // PC send time of the newest command
float    cmdU = 0.0f;
unsigned long lastCmdMs = 0;
uint32_t lastCmdUs = 0;
IPAddress peerIP;
uint16_t  peerPort = 0;

// Lists the 2.4 GHz networks the robot can see (helps to find a wrong name / 5 GHz problem)
void listNetworks() {
  Serial.println("Networks the robot can see:");
  int n = WiFi.scanNetworks();
  if (n <= 0) { Serial.println("  (none found - is the hotspot on, and set to 2.4 GHz / Maximise Compatibility?)"); return; }
  for (int i = 0; i < n; i++) {
    Serial.print("  \""); Serial.print(WiFi.SSID(i).c_str()); Serial.print("\"  signal ");
    Serial.println((int)WiFi.RSSI(i));
  }
  Serial.print("Looking for: \""); Serial.print(WIFI_SSID); Serial.println("\"");
}

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(300); Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(false);                        // WiFi power-saving adds random delay
    Serial.print("Connected. Robot IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi NOT connected - check WIFI_SSID / WIFI_PASS (2.4 GHz only)");
    listNetworks();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pwmSetup(ENA, 0);
  pwmSetup(ENB, 1);
  setBoth(0);
  pinMode(LEFT_PIN, INPUT);
  pinMode(RIGHT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(LEFT_PIN), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_PIN), isrR, RISING);
  connectWifi();
  udp.begin(UDP_PORT);
  Serial.println("Listening for commands on UDP port 4210");
}

void loop() {
  // 1. receive commands (drain everything that has arrived)
  while (udp.parsePacket() > 0) {
    uint8_t buf[32];
    int n = udp.read(buf, sizeof(buf));
    if (n != 16) continue;
    uint32_t seq; float u; double tpc;
    memcpy(&seq, buf, 4);
    memcpy(&u, buf + 4, 4);
    memcpy(&tpc, buf + 8, 8);
    unsigned long nowMs = millis();
    bool fresh = !haveCmd || (nowMs - lastCmdMs > 1000) || ((int32_t)(seq - lastSeq) > 0);
    if (!fresh) continue;                        // old / reordered packet
    haveCmd = true;
    lastSeq = seq; lastTpc = tpc; cmdU = u;
    lastCmdMs = nowMs; lastCmdUs = micros();
    peerIP = udp.remoteIP(); peerPort = udp.remotePort();
  }

  // 2. fail-safe and motor output
  bool failsafe = !haveCmd || (millis() - lastCmdMs > FAILSAFE_MS);
  int duty = 0;
  if (!failsafe) {
    float d = cmdU * 255.0f;
    if (d < 0) d = 0;
    duty = (int)(d + 0.5f);
    if (duty > DUTY_MAX) duty = DUTY_MAX;
  }
  setBoth(duty);

  // 3. send feedback at 50 Hz
  static unsigned long lastFb = 0;
  if (haveCmd && millis() - lastFb >= FEEDBACK_MS) {
    lastFb = millis();
    float holdS = (micros() - lastCmdUs) / 1.0e6f;
    float rl = rpmFrom(chL), rr = rpmFrom(chR);
    uint8_t fs = failsafe ? 1 : 0;
    uint8_t out[25];
    memcpy(out, &lastSeq, 4);
    memcpy(out + 4, &lastTpc, 8);
    memcpy(out + 12, &holdS, 4);
    memcpy(out + 16, &rl, 4);
    memcpy(out + 20, &rr, 4);
    out[24] = fs;
    udp.beginPacket(peerIP, peerPort);
    udp.write(out, 25);
    udp.endPacket();
  }

  // 3b. if WiFi is lost, start a fresh connection attempt every 15 s
  static unsigned long lastTry = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastTry > 15000) {
    lastTry = millis();
    Serial.println("WiFi not connected - trying again (check name/password, 2.4 GHz)");
    listNetworks();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  // 4. status line once a second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("IP "); Serial.print(WiFi.localIP());
    Serial.print("  duty "); Serial.print(duty);
    Serial.print("  rpm L "); Serial.print(rpmFrom(chL), 1);
    Serial.print(" R "); Serial.print(rpmFrom(chR), 1);
    Serial.println(failsafe ? "  FAILSAFE (no commands)" : "  running");
  }
}
