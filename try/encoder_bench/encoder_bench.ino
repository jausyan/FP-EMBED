// Encoder bench test, Arduino IDE version: JGA25-370 + L298N (HW-095) + ESP32 (see WIRING.md)
// Board: "ESP32 Dev Module", Serial Monitor: 115200 baud. Works with ESP32 core 2.x and 3.x.
// Motor L: 5 s forward, 5 s reverse, repeating. Turn the shaft by hand too: counts / Hz / rpm / direction are printed.
// Serial: send 'z' to zero the counts.
#include <Arduino.h>

// ---- settings ---------------------------------------------------------------------------------
const bool     USE_RIGHT    = false;   // false = test LEFT motor only
const int      AUTO_PWM_PCT = 50;      // drive duty for the auto cycle
const uint32_t PHASE_MS     = 5000;    // forward / reverse duration
const float    GEAR_RATIO   = 34.0f;   // CHANGE to the ratio printed on your motor
const float    ENC_PPR      = 11.0f;   // pulses/rev/channel on the motor shaft
const float    COUNTS_PER_REV = ENC_PPR * 4.0f * GEAR_RATIO;   // x4 decoding, per output-shaft rev

// ---- pins -------------------------------------------------------------------------------------
const int ENC_L_A = 34, ENC_L_B = 35;   // left  encoder (input-only pins)
const int ENC_R_A = 32, ENC_R_B = 13;   // right encoder
const int IN1 = 25, IN2 = 26;           // L298N left  motor (OUT1/OUT2)
const int IN3 = 27, IN4 = 33;           // L298N right motor (OUT3/OUT4)

// ---- PWM wrapper for core 2.x / 3.x -----------------------------------------------------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, 20000, 8)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, 20000, 8); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(ch, duty)
#endif

struct Enc {
  int a, b;
  volatile int32_t count;
  volatile uint32_t bad;
  volatile uint8_t last;
  int32_t prevCount;
};
Enc encL = {ENC_L_A, ENC_L_B, 0, 0, 0, 0};
Enc encR = {ENC_R_A, ENC_R_B, 0, 0, 0, 0};

// state table: index = (old<<2)|new, value = +1 / -1 / 0 (no change) / 2 (invalid)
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
  pinMode(e.a, INPUT_PULLUP); pinMode(e.b, INPUT_PULLUP);   // no-op on GPIO34/35
  e.last = (digitalRead(e.a) << 1) | digitalRead(e.b);
  attachInterrupt(e.a, ia, CHANGE);
  attachInterrupt(e.b, ib, CHANGE);
}

// both IN pins of a motor are PWM pins; the idle one stays at duty 0 (LOW). ENA/ENB jumpers stay ON.
void drive(int pct, bool rev) {
  int duty = constrain(pct, 0, 100) * 255 / 100;
  PWM_WRITE(IN1, 0, rev ? 0 : duty);  PWM_WRITE(IN2, 1, rev ? duty : 0);
  if (USE_RIGHT) { PWM_WRITE(IN3, 2, rev ? 0 : duty);  PWM_WRITE(IN4, 3, rev ? duty : 0); }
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
  PWM_ATTACH(IN1, 0); PWM_ATTACH(IN2, 1);
  if (USE_RIGHT) { PWM_ATTACH(IN3, 2); PWM_ATTACH(IN4, 3); }
  drive(0, false);
  encInit(encL, isrLA, isrLB);
  if (USE_RIGHT) encInit(encR, isrRA, isrRB);
  Serial.printf("\nEncoder bench ready. %.0f counts per output-shaft turn.\n", COUNTS_PER_REV);
}

void loop() {
  static uint32_t t0 = millis();
  static int phase = -1;                           // 0 = forward, 1 = reverse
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
