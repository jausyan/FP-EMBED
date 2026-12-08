// Encoder bench test: JGA25-370 (x2) + HW-095 (L298N) + ESP32 (see WIRING.md / wiring.svg)
// Turn a wheel/shaft by hand and watch the serial monitor (115200):
//   cnt = quadrature counts (x4)   Hz = pulse rate on channel A   rpm = output-shaft rpm   dir = FWD/REV/STOP
//   bad = invalid A/B transitions (must stay 0; if it grows -> loose wire / add 10k pull-ups to 3V3)
// Auto cycle: both motors 5 s forward, then 5 s reverse, repeating, at AUTO_PWM_PCT. Serial: z = zero counts.
#include <Arduino.h>

// ---- pins --------------------------------------------------------------------------------------
constexpr int ENC_L_A = 34, ENC_L_B = 35;   // left  encoder (input-only pins)
constexpr int ENC_R_A = 32, ENC_R_B = 13;   // right encoder (normal GPIOs, board has no 36/39)
constexpr int IN1 = 25, IN2 = 26;           // L298 left  motor  (OUT1/OUT2)
constexpr int IN3 = 27, IN4 = 33;           // L298 right motor  (OUT3/OUT4)

// ---- motor data: CHANGE GEAR_RATIO to what is printed on your motor ----------------------------
constexpr bool USE_RIGHT = false;       // false = bench-test the LEFT motor only
constexpr int AUTO_PWM_PCT = 50;          // drive duty for the auto cycle
constexpr uint32_t PHASE_MS = 5000;     // forward / reverse duration

constexpr float GEAR_RATIO = 34.0f;
constexpr float ENC_PPR    = 11.0f;                        // pulses/rev/channel on the motor shaft
constexpr float COUNTS_PER_REV = ENC_PPR * 4.0f * GEAR_RATIO;  // x4 decoding, per output-shaft rev

struct Enc {
  int a, b;
  volatile int32_t count = 0;
  volatile uint32_t bad = 0;
  volatile uint8_t last = 0;
  int32_t prevCount = 0;
  Enc(int a_, int b_) : a(a_), b(b_) {}
};
Enc encL{ENC_L_A, ENC_L_B}, encR{ENC_R_A, ENC_R_B};

// quadrature state table: index = (old<<2)|new, value = +1 / -1 / 0 (no change) / 2 (invalid)
static const int8_t QTAB[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};

void IRAM_ATTR onEdge(Enc* e) {
  uint8_t s = (digitalRead(e->a) << 1) | digitalRead(e->b);
  int8_t d = QTAB[(e->last << 2) | s];
  if (d == 2) e->bad++; else e->count += d;
  e->last = s;
}
void IRAM_ATTR isrLA() { onEdge(&encL); }
void IRAM_ATTR isrLB() { onEdge(&encL); }
void IRAM_ATTR isrRA() { onEdge(&encR); }
void IRAM_ATTR isrRB() { onEdge(&encR); }

void encInit(Enc& e, void (*ia)(), void (*ib)()) {
  pinMode(e.a, INPUT_PULLUP); pinMode(e.b, INPUT_PULLUP);   // no-op on GPIO34/35 (input-only, no pull-ups)
  e.last = (digitalRead(e.a) << 1) | digitalRead(e.b);
  attachInterrupt(e.a, ia, CHANGE);
  attachInterrupt(e.b, ib, CHANGE);
}

void drive(int pct, bool rev) {                   // IN pins carry PWM, ENA/ENB jumpers stay ON
  int duty = constrain(pct, 0, 100) * 255 / 100;
  int fwdL = rev ? IN2 : IN1, offL = rev ? IN1 : IN2;
  int fwdR = rev ? IN4 : IN3, offR = rev ? IN3 : IN4;
  ledcWrite(0, 0); ledcWrite(1, 0); ledcWrite(2, 0); ledcWrite(3, 0);
  ledcAttachPin(fwdL, 0); ledcDetachPin(offL); digitalWrite(offL, LOW);
  ledcWrite(0, duty);
  if (USE_RIGHT) { ledcAttachPin(fwdR, 2); ledcDetachPin(offR); digitalWrite(offR, LOW); ledcWrite(2, duty); }
}

void report(const char* name, Enc& e, float dt) {
  int32_t c = e.count, d = c - e.prevCount;
  e.prevCount = c;
  float cps = d / dt;                              // counts per second
  float hz  = fabsf(cps) / 4.0f;                   // pulse rate of one channel
  float rpm = cps / COUNTS_PER_REV * 60.0f;        // output shaft
  Serial.printf("%s cnt=%7ld  %7.1f Hz  %7.1f rpm  %-4s bad=%lu   ", name, (long)c, hz, rpm,
                d > 0 ? "FWD" : d < 0 ? "REV" : "STOP", (unsigned long)e.bad);
}

void setup() {
  Serial.begin(115200);
  for (int p : {IN1, IN2, IN3, IN4}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int ch = 0; ch < 4; ch++) ledcSetup(ch, 20000, 8);   // 20 kHz, 8 bit
  encInit(encL, isrLA, isrLB);
  if (USE_RIGHT) encInit(encR, isrRA, isrRB);
  Serial.printf("\nEncoder bench ready. %.0f counts per output-shaft turn. Turn a shaft by hand.\n", COUNTS_PER_REV);
}

void loop() {
  static uint32_t t0 = millis();
  static int phase = -1;                          // 0 = forward, 1 = reverse
  while (Serial.available()) {
    if (Serial.read() == 'z') { encL.count = encR.count = 0; encL.prevCount = encR.prevCount = 0; encL.bad = encR.bad = 0; }
  }
  uint32_t now = millis();
  int ph = (now / PHASE_MS) % 2;
  if (ph != phase) {
    phase = ph;
    drive(AUTO_PWM_PCT, phase == 1);
    Serial.printf("\n--- %s at %d %% PWM ---\n", phase ? "REVERSE" : "FORWARD", AUTO_PWM_PCT);
  }
  if (now - t0 >= 200) {
    float dt = (now - t0) / 1000.0f; t0 = now;
    report("L", encL, dt); if (USE_RIGHT) report("R", encR, dt); Serial.println();
  }
}
