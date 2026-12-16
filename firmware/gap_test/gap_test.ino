// Diagnostic: prints the time gap (in milliseconds) between consecutive pulses
// from the LEFT sensor. Turn the left wheel SLOWLY by hand, about one turn
// every 3 seconds. Serial Monitor at 115200 baud.
// Type 'r' + Enter to reset the pulse number.

const int PIN_LEFT = 34;
volatile unsigned long lastUs = 0, gapUs[256];
volatile unsigned int head = 0;
unsigned int tail = 0;

void IRAM_ATTR isr() {
  unsigned long now = micros();
  unsigned long g = now - lastUs;
  lastUs = now;
  gapUs[head & 255] = g;
  head++;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LEFT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LEFT), isr, RISING);
  Serial.println("Turn the left wheel slowly. Each line = one pulse: number, gap in ms");
}

void loop() {
  static unsigned int n = 0;
  if (Serial.available() && Serial.read() == 'r') { n = 0; tail = head; Serial.println("--- reset ---"); }
  while (tail != head) {
    unsigned long g = gapUs[tail & 255];
    tail++; n++;
    Serial.print(n); Serial.print(": "); Serial.println(g / 1000.0, 2);
  }
}
