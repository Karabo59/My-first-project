// Step test: apply known PWM steps to BOTH motors and log encoder counts
// every 10 ms, so the PC can fit the real motor gain and time constant.
//
// Run with the wheels OFF THE GROUND. Start it from the PC with capture_step.py
// (it sends the letter 'g'), or type g in the Serial Monitor (115200 baud).

// ---- motor driver pins (same as motor_test) ----
const int ENA = 25, IN1 = 26, IN2 = 27;   // left motor
const int ENB = 33, IN3 = 18, IN4 = 19;   // right motor

// ---- speed sensor pins ----
const int LEFT_PIN = 34, RIGHT_PIN = 35;

// ---- PWM ----
const int PWM_FREQ = 2000;
const int PWM_BITS = 8;                   // duty 0-255
const int DUTY_MAX = 204;                 // 80% cap to protect the 3-6V motors

// ---- test plan ----
const int STEP_DUTIES[] = {150, 175, 204};            // ~59%, 69%, 80%
const int N_STEPS = sizeof(STEP_DUTIES) / sizeof(STEP_DUTIES[0]);
const unsigned long REST_MS = 1500;       // motors off before each step
const unsigned long RUN_MS = 2500;        // motors on for each step
const unsigned long SAMPLE_MS = 10;       // log interval

// ---- pulse filter (same as pulse_count.ino): one pulse per slot ----
//  1. ignore a pulse less than 2 ms after the last accepted one (chatter)
//  2. ignore a pulse sooner than 50% of the last accepted gap (2nd pulse per slot)
//  3. after 250 ms with no pulse, accept the next one and start fresh
const unsigned long MIN_GAP_US = 2000, IDLE_US = 250000, FRAC_PCT = 50;
struct Chan { volatile unsigned long count, lastUs, refUs; volatile bool started; };
Chan chL = {0, 0, 0, false}, chR = {0, 0, 0, false};
#define leftCount  chL.count
#define rightCount chR.count

void IRAM_ATTR onEdge(Chan &c) {
  unsigned long now = micros();
  if (!c.started) { c.started = true; c.lastUs = now; c.refUs = 0; c.count++; return; }
  unsigned long g = now - c.lastUs;
  if (g < MIN_GAP_US) return;
  if (g > IDLE_US) { c.lastUs = now; c.refUs = 0; c.count++; return; }
  if (c.refUs > 0 && g * 100UL < FRAC_PCT * c.refUs) return;
  c.refUs = g; c.lastUs = now; c.count++;
}
void IRAM_ATTR leftISR()  { onEdge(chL); }
void IRAM_ATTR rightISR() { onEdge(chR); }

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

void setBoth(int duty) {                  // forward only
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  pwmWrite(ENA, 0, duty);
  pwmWrite(ENB, 1, duty);
  if (duty == 0) {                        // fully off
    digitalWrite(IN1, LOW); digitalWrite(IN3, LOW);
  }
}

void logPhase(unsigned long t0, int duty, unsigned long durationMs) {
  setBoth(duty);
  unsigned long start = millis();
  unsigned long nextSample = start;
  while (millis() - start < durationMs) {
    if (millis() >= nextSample) {
      nextSample += SAMPLE_MS;
      noInterrupts();
      unsigned long l = leftCount, r = rightCount;
      interrupts();
      Serial.printf("%lu,%d,%lu,%lu\n", millis() - t0, duty, l, r);
    }
  }
}

void runTest() {
  Serial.println("t_ms,duty,left,right");
  noInterrupts(); chL.count = 0; chR.count = 0; chL.started = false; chR.started = false; interrupts();
  unsigned long t0 = millis();
  for (int s = 0; s < N_STEPS; s++) {
    logPhase(t0, 0, REST_MS);
    logPhase(t0, STEP_DUTIES[s], RUN_MS);
  }
  logPhase(t0, 0, REST_MS);
  setBoth(0);
  Serial.println("DONE");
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
  attachInterrupt(digitalPinToInterrupt(LEFT_PIN), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_PIN), rightISR, RISING);
  Serial.println("READY - send 'g' to start the step test");
}

void loop() {
  if (Serial.available() && Serial.read() == 'g') {
    runTest();
  }
}
