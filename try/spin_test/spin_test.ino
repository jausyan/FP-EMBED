// Spin test bench, 2 motors, final wiring (../wiring_scheme.svg): ESP32 DevKit + L298N + 2x JGA25-370.
// Board: "ESP32 Dev Module", Serial Monitor 115200 baud. Works with ESP32 core 2.x and 3.x.
// Cycle: ramp up -> 5 s forward -> stop 1 s -> ramp up -> 5 s backward -> stop 1 s -> repeat.
// "Forward" = robot forward: the right motor faces the other way, so MOTOR_R_SIGN / ENC_R_SIGN are -1 (as in src/config.h).
// If a wheel turns the wrong way flip its MOTOR_x_SIGN; if its count goes DOWN while it turns forward flip its ENC_x_SIGN.
// Serial: 'z' zero counts | 'p' pause / resume | '+' / '-' change PWM by 5 %
#include <Arduino.h>

// ---- settings ---------------------------------------------------------------------------------
int            pwmPct   = 40;          // drive duty (%). Start low; raise with '+'
const uint32_t RUN_MS   = 5000;        // forward / backward duration
const uint32_t STOP_MS  = 1000;        // pause between moves
const uint32_t RAMP_MS  = 500;         // soft start
const int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = -1;
const int ENC_L_SIGN   = +1, ENC_R_SIGN   = -1;
const float GEAR_RATIO = 34.0f;        // CHANGE to the ratio printed on your motor
const float ENC_PPR = 11.0f;           // pulses/rev/channel on the motor shaft
const float COUNTS_PER_REV = ENC_PPR * 4.0f * GEAR_RATIO;   // x4 decoding, per output-shaft rev

// ---- pins (wiring_scheme.svg) -----------------------------------------------------------------
const int IN1 = 25, IN2 = 26;          // L298N left  motor (OUT1/OUT2)
const int IN3 = 27, IN4 = 33;          // L298N right motor (OUT3/OUT4)
const int ENC_L_A = 34, ENC_L_B = 35;
const int ENC_R_A = 36, ENC_R_B = 39;  // IO36 = SENSOR_VP, IO39 = SENSOR_VN

// ---- PWM wrapper for core 2.x / 3.x -----------------------------------------------------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, 20000, 8)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, 20000, 8); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(ch, duty)
#endif

struct Enc {
  int a, b, sign;
  volatile int32_t count;
  volatile uint32_t bad;
  volatile uint8_t last;
  int32_t prevCount;
};
Enc encL = {ENC_L_A, ENC_L_B, ENC_L_SIGN, 0, 0, 0, 0};
Enc encR = {ENC_R_A, ENC_R_B, ENC_R_SIGN, 0, 0, 0, 0};

static const int8_t QTAB[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};

void IRAM_ATTR onEdge(Enc* e) {
  uint8_t s = (digitalRead(e->a) << 1) | digitalRead(e->b);
  int8_t d = QTAB[(e->last << 2) | s];
  if (d == 2) e->bad++; else e->count += d * e->sign;
  e->last = s;
}
void IRAM_ATTR isrLA() { onEdge(&encL); }
void IRAM_ATTR isrLB() { onEdge(&encL); }
void IRAM_ATTR isrRA() { onEdge(&encR); }
void IRAM_ATTR isrRB() { onEdge(&encR); }

void encInit(Enc& e, void (*ia)(), void (*ib)()) {
  pinMode(e.a, INPUT_PULLUP); pinMode(e.b, INPUT_PULLUP);   // pull-ups do nothing on GPIO34-39
  e.last = (digitalRead(e.a) << 1) | digitalRead(e.b);
  attachInterrupt(e.a, ia, CHANGE);
  attachInterrupt(e.b, ib, CHANGE);
}

// speed in -100..100 (robot-forward positive). ENA/ENB jumpers stay ON; idle IN pin stays at duty 0.
void motorL(int pct) {
  pct *= MOTOR_L_SIGN;
  int d = abs(constrain(pct, -100, 100)) * 255 / 100;
  PWM_WRITE(IN1, 0, pct > 0 ? d : 0);  PWM_WRITE(IN2, 1, pct < 0 ? d : 0);
}
void motorR(int pct) {
  pct *= MOTOR_R_SIGN;
  int d = abs(constrain(pct, -100, 100)) * 255 / 100;
  PWM_WRITE(IN3, 2, pct > 0 ? d : 0);  PWM_WRITE(IN4, 3, pct < 0 ? d : 0);
}
void motors(int pct) { motorL(pct); motorR(pct); }

void report(const char* name, Enc& e, float dt) {
  int32_t c = e.count, d = c - e.prevCount;
  e.prevCount = c;
  float cps = d / dt;
  Serial.printf("%s cnt=%7ld %7.1f Hz %7.1f rpm %-4s bad=%lu  ", name, (long)c, fabsf(cps) / 4.0f,
                cps / COUNTS_PER_REV * 60.0f, d > 0 ? "FWD" : d < 0 ? "REV" : "STOP", (unsigned long)e.bad);
}

void setup() {
  Serial.begin(115200);
  PWM_ATTACH(IN1, 0); PWM_ATTACH(IN2, 1); PWM_ATTACH(IN3, 2); PWM_ATTACH(IN4, 3);
  motors(0);
  encInit(encL, isrLA, isrLB);
  encInit(encR, isrRA, isrRB);
  Serial.printf("\nSpin test ready: %.0f counts per output-shaft turn, PWM %d %%.\n", COUNTS_PER_REV, pwmPct);
  Serial.println("Keys: z zero | p pause | + / - PWM +-5 %");
}

void loop() {
  static uint32_t tPhase = millis(), tPrint = millis();
  static int step = 0;                 // 0 fwd, 1 stop, 2 back, 3 stop
  static bool paused = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') { encL.count = encR.count = 0; encL.prevCount = encR.prevCount = 0; encL.bad = encR.bad = 0; }
    else if (c == 'p') { paused = !paused; if (paused) motors(0); tPhase = millis(); Serial.println(paused ? "-- paused --" : "-- resumed --"); }
    else if (c == '+') pwmPct = min(pwmPct + 5, 100);
    else if (c == '-') pwmPct = max(pwmPct - 5, 0);
  }
  uint32_t now = millis();

  if (!paused) {
    uint32_t len = (step % 2 == 0) ? RUN_MS : STOP_MS;
    if (now - tPhase >= len) {
      tPhase = now; step = (step + 1) % 4;
      Serial.printf("\n--- %s ---\n", step == 0 ? "FORWARD" : step == 2 ? "BACKWARD" : "STOP");
    }
    if (step % 2 == 1) motors(0);
    else {
      int pct = pwmPct;
      uint32_t t = now - tPhase;
      if (t < RAMP_MS) pct = pwmPct * t / RAMP_MS;       // soft start
      motors(step == 0 ? pct : -pct);
    }
  }

  if (now - tPrint >= 200) {
    float dt = (now - tPrint) / 1000.0f; tPrint = now;
    report("L", encL, dt); report("R", encR, dt); Serial.println();
  }
}
