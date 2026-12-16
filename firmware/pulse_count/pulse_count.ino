// Pulse counter for the hand-turn test, WITH the double-pulse filter.
// Prints the filtered pulse count of each wheel every 200 ms.
// Type 'r' + Enter in the Serial Monitor to reset both counts to 0.
// Serial Monitor must be set to 115200 baud.
//
// Filter rules (per sensor):
//  1. ignore a pulse less than 2 ms after the last accepted one (chatter bursts)
//  2. ignore a pulse that arrives sooner than 50% of the last accepted gap
//     (the second pulse the sensor gives for each slot)
//  3. after 250 ms with no pulse, accept the next one and start fresh

const int PIN_LEFT  = 34;
const int PIN_RIGHT = 35;
const unsigned long MIN_GAP_US  = 2000;
const unsigned long IDLE_US     = 250000;
const unsigned long FRAC_PCT    = 50;      // percent

struct Chan {
  volatile unsigned long count;
  volatile unsigned long lastUs;
  volatile unsigned long refUs;
  volatile bool started;
};
Chan L = {0, 0, 0, false}, R = {0, 0, 0, false};

void IRAM_ATTR onEdge(Chan &c) {
  unsigned long now = micros();
  if (!c.started) { c.started = true; c.lastUs = now; c.refUs = 0; c.count++; return; }
  unsigned long g = now - c.lastUs;
  if (g < MIN_GAP_US) return;
  if (g > IDLE_US) { c.lastUs = now; c.refUs = 0; c.count++; return; }
  if (c.refUs > 0 && g * 100UL < FRAC_PCT * c.refUs) return;
  c.refUs = g; c.lastUs = now; c.count++;
}
void IRAM_ATTR isrL() { onEdge(L); }
void IRAM_ATTR isrR() { onEdge(R); }

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LEFT, INPUT);
  pinMode(PIN_RIGHT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LEFT), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_RIGHT), isrR, RISING);
  Serial.println("Ready. Turn a wheel by hand. Send 'r' to reset the counts.");
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') {
    noInterrupts();
    L.count = 0; R.count = 0; L.started = false; R.started = false;
    interrupts();
    Serial.println("--- reset ---");
  }
  static unsigned long t0 = 0;
  if (millis() - t0 >= 200) {
    t0 = millis();
    Serial.print("LEFT: ");  Serial.print(L.count);
    Serial.print("    RIGHT: "); Serial.println(R.count);
  }
}
