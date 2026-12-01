#include "drive.h"

#include "config.h"
#include "console.h"

namespace drive {

namespace {

// Reglerwerte wurden bei TUNED_AT_V eingestellt. Bei höherer Spannung braucht es weniger PWM
// für dieselbe Wirkung, deshalb alle PWM-Werte umrechnen.
constexpr float V_SCALE = TUNED_AT_V / SUPPLY_V;
constexpr float S_KFF = KFF * V_SCALE;
constexpr float S_FF_OFFSET = FF_OFFSET * V_SCALE;
constexpr float S_PWM_OFFSET = PWM_OFFSET * V_SCALE;
constexpr float S_KP = KP * V_SCALE;
constexpr float S_KI = KI * V_SCALE;
constexpr float S_I_LIMIT = I_LIMIT_PWM * V_SCALE;
constexpr float S_KSYNC = KSYNC * V_SCALE;
constexpr float S_SETTLE_PWM = SETTLE_PWM * V_SCALE;
constexpr float PWM_MAX = MOTOR_V_MAX >= SUPPLY_V ? 255.0f : 255.0f * MOTOR_V_MAX / SUPPLY_V;

// ------------------------- Encoder -------------------------
volatile long encL = 0, encR = 0;
volatile uint8_t stateL = 0, stateR = 0;
// Index = (alter Zustand << 2) | neuer Zustand, Zustand = (A << 1) | B
DRAM_ATTR const int8_t QUAD[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};

void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  encL -= QUAD[(stateL << 2) | s];  // Zählrichtung umgedreht: vorwärts zählt so positiv
  stateL = s;
}

void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  encR += QUAD[(stateR << 2) | s];  // vorwärts zählt so positiv (am Roboter geprüft)
  stateR = s;
}

// ------------------------- Motoren -------------------------
bool motorsOn = false;

void pwmSetup(int pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
  ledcSetup(channel, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, channel);
#endif
}

void pwmWrite(int pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// pwm: -255 ... 255, 0 = Kurzschlussbremse
void setMotor(int in1, int in2, int pwmPin, uint8_t ch, float pwm, bool invert) {
  float p = constrain(pwm, -255.0f, 255.0f);
  if (invert) p = -p;
  digitalWrite(in1, p >= 0 ? HIGH : LOW);
  digitalWrite(in2, p <= 0 ? HIGH : LOW);
  // 0 ... 255 auf die Hardware-Auflösung (PWM_RES Bit) abbilden: feinere Stufen bei kleinen Werten
  pwmWrite(pwmPin, ch, (uint32_t)lroundf(fabsf(p) * ((1u << PWM_RES) - 1) / 255.0f));
}

void setLeft(float pwm) { setMotor(PIN_L_IN1, PIN_L_IN2, PIN_L_PWM, 0, pwm, INVERT_LEFT); }
void setRight(float pwm) { setMotor(PIN_R_IN1, PIN_R_IN2, PIN_R_PWM, 1, pwm, INVERT_RIGHT); }

// ------------------------- Fahrplan -------------------------
struct Move {
  bool active = false;
  bool wallSteer = false;
  float distL = 0, distR = 0;  // Soll-Strecken der Räder in mm
  float total = 0;             // Strecke des Rads mit dem längeren Weg
  float vMax = 0;
  float sTrap = 0, vTrap = 0;  // Grobplan (Trapez mit sanftem Anfahren)
  float a = 0;                 // Beschleunigung des Grobplans (wird sanft aufgebaut)
  float hist[SMOOTH_STEPS] = {};  // letzte Werte von sTrap für den gleitenden Mittelwert
  int histIdx = 0;
  float s = 0, v = 0;          // geglätteter Plan: Sollweg / Sollgeschwindigkeit entlang 'total'
  float steer = 0;             // Lenkversatz in mm (rechtes Rad +, linkes Rad -)
  float integL = 0, integR = 0;
  long startL = 0, startR = 0;
  uint32_t endPlanMs = 0;
};
Move mv;
bool lastMoveOk = true;
bool telemetry = false;  // Befehl T: Regeldaten jeder Fahrt ausgeben

float feedForward(float v) {
  if (v > 0) return S_KFF * v + S_FF_OFFSET;
  if (v < 0) return S_KFF * v - S_FF_OFFSET;
  return 0;
}

// Während der Fahrt nie unter die Anlauf-PWM fallen (sonst fährt der Roboter in Schüben).
// Ausnahme: Läuft das Rad deutlich voraus, darf es bis auf 0 herunter.
float keepMoving(float pwm, float dir, float err) {
  float ahead = -err * (dir >= 0 ? 1 : -1);
  float minPwm = (ahead > AHEAD_RELEASE_MM) ? 0.0f : S_PWM_OFFSET;
  if (dir > 0) return constrain(pwm, minPwm, PWM_MAX);
  if (dir < 0) return constrain(pwm, -PWM_MAX, -minPwm);
  return constrain(pwm, -PWM_MAX, PWM_MAX);
}

// PI-Regler eines Rads mit Vorsteuerung. Anti-Windup: an der Grenze wächst der I-Anteil nicht weiter.
// sync: Zusatz aus der Gleichlaufregelung (hält beide Räder auf gleichem Fortschritt)
float wheelPwm(float err, float &integ, float vWheel, float dir, float dt, float sync) {
  float iMax = S_I_LIMIT / S_KI;
  float newInteg = constrain(integ + err * dt, -iMax, iMax);
  float raw = feedForward(vWheel) + S_KP * err + S_KI * newInteg + sync;
  float out = keepMoving(raw, dir, err);
  if (out == raw) integ = newInteg;
  return out;
}

// Endphase: mit Anlauf-PWM ans Ziel kriechen, dort bremsen
bool wheelSettle(float err, float dir, float &pwm) {
  float ahead = err * (dir >= 0 ? 1 : -1);
  if (dir == 0 || ahead < DONE_TOL_MM) {
    pwm = 0;
    return true;
  }
  pwm = dir > 0 ? S_SETTLE_PWM : -S_SETTLE_PWM;
  return false;
}

void finish(bool ok) {
  setLeft(0);
  setRight(0);
  mv.active = false;
  lastMoveOk = ok;
}

bool start(float distL, float distR, float speed, bool wallSteer) {
  if (!motorsOn) {
    Con.println(F("Motoren sind aus"));
    return false;
  }
  float total = max(fabsf(distL), fabsf(distR));
  if (total < 1.0f || speed <= 0) return false;
  mv = Move();
  mv.distL = distL;
  mv.distR = distR;
  mv.total = total;
  mv.vMax = speed;
  mv.wallSteer = wallSteer;
  counts(mv.startL, mv.startR);
  mv.active = true;
  return true;
}

}  // namespace

void begin() {
  pinMode(PIN_L_IN1, OUTPUT);
  pinMode(PIN_L_IN2, OUTPUT);
  pinMode(PIN_R_IN1, OUTPUT);
  pinMode(PIN_R_IN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pwmSetup(PIN_L_PWM, 0);
  pwmSetup(PIN_R_PWM, 1);

  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  stateL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  stateR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrR, CHANGE);

  disable();
}

void enable() {
  brake();
  digitalWrite(PIN_STBY, HIGH);
  motorsOn = true;
}

void disable() {
  mv.active = false;
  brake();
  digitalWrite(PIN_STBY, LOW);
  motorsOn = false;
}

void brake() {
  setLeft(0);
  setRight(0);
}

void counts(long &left, long &right) {
  noInterrupts();
  left = encL;
  right = encR;
  interrupts();
}

bool straight(float mm, float speed, bool wallSteer) { return start(mm, mm, speed, wallSteer); }

bool turn(float deg, float speed) {
  float wheel = deg * PI / 180.0f * TRACK_WIDTH_MM / 2.0f;
  return start(-wheel, wheel, speed, false);
}

bool busy() { return mv.active; }
bool lastOk() { return lastMoveOk; }

void abort(const char *reason) {
  if (!mv.active) return;
  Con.printf("!! Fahrt abgebrochen: %s\n", reason);
  finish(false);
}

float remaining() { return mv.active ? mv.total - mv.s : 0.0f; }
float speed() { return mv.active ? mv.v : 0.0f; }

void shortenTo(float remainingMm) {
  if (!mv.active || mv.distL != mv.distR || mv.distL <= 0) return;  // nur Geradeaus vorwärts
  // nicht kürzer als der Bremsweg des Grobplans, sonst ruckt der Roboter
  float brakeEnd = mv.sTrap + mv.vTrap * mv.vTrap / (2.0f * ACCEL_MM_S2);
  float newTotal = max(mv.s + remainingMm, brakeEnd);
  if (newTotal < mv.total) {
    mv.total = newTotal;
    mv.distL = mv.distR = newTotal;
  }
}

void update(float dt, float steerRadS) {
  if (!mv.active) return;

  // Grobplan (Trapez): hochrampen, rechtzeitig vor dem Ziel bremsen
  float rest = mv.total - mv.sTrap;
  float vBrake = sqrtf(2.0f * ACCEL_MM_S2 * max(rest, 0.0f));
  float vTarget = min(mv.vMax, vBrake);
  if (mv.sTrap == 0 && mv.vTrap == 0) mv.vTrap = min(V_START_MM_S, vTarget);  // nicht unter der Mindestdrehzahl starten
  if (mv.vTrap < vTarget) {
    // Sanft anfahren: Die Beschleunigung steigt langsam bis ACCEL_MM_S2.
    // Kurz vor der Höchstgeschwindigkeit wird sie wieder abgebaut, damit er weich einläuft.
    float aUp = min(mv.a + JERK_MM_S3 * dt, ACCEL_MM_S2);
    float aLimit = sqrtf(2.0f * JERK_MM_S3 * max(vTarget - mv.vTrap, 0.0f));
    mv.a = min(aUp, max(aLimit, JERK_MM_S3 * dt));
    mv.vTrap = min(mv.vTrap + mv.a * dt, vTarget);
  } else {
    mv.vTrap = vTarget;  // Bremskurve
    mv.a = 0;
  }
  mv.sTrap = min(mv.sTrap + mv.vTrap * dt, mv.total);

  // Feinplan: gleitender Mittelwert des Grobplans über SMOOTH_STEPS Regeltakte. Das macht aus dem
  // Trapez eine S-Kurve: Bremsen setzt sanft ein und läuft sanft aus (kein Nicken/Wippen beim
  // Anhalten). Der Mittelwert ändert die Strecke nicht, er kommt nur SMOOTH_STEPS Takte später an.
  mv.hist[mv.histIdx] = mv.sTrap;
  mv.histIdx = (mv.histIdx + 1) % SMOOTH_STEPS;
  float sum = 0;
  bool allDone = true;
  for (int i = 0; i < SMOOTH_STEPS; i++) {
    sum += mv.hist[i];
    if (mv.hist[i] < mv.total) allDone = false;
  }
  float sNew = allDone ? mv.total : min(sum / SMOOTH_STEPS, mv.total);
  mv.v = (sNew - mv.s) / dt;
  mv.s = sNew;

  // Lenken: das rechte Rad etwas vor, das linke etwas zurück (bzw. umgekehrt)
  if (mv.wallSteer && mv.s < mv.total) {
    mv.steer += constrain(steerRadS, -W_MAX, W_MAX) * TRACK_WIDTH_MM / 2.0f * dt;
  }

  float kL = mv.distL / mv.total, kR = mv.distR / mv.total;
  long cL, cR;
  counts(cL, cR);
  float errL = mv.s * kL - mv.steer - (cL - mv.startL) * MM_PER_COUNT;
  float errR = mv.s * kR + mv.steer - (cR - mv.startR) * MM_PER_COUNT;

  if (fabsf(errL) > MAX_FOLLOW_ERR_MM || fabsf(errR) > MAX_FOLLOW_ERR_MM) {
    bool left = fabsf(errL) > fabsf(errR);
    float err = left ? errL : errR;
    Con.printf("   Rueckstand links %.1f mm, rechts %.1f mm\n", errL, errR);
    abort(err > 0 ? (left ? "linkes Rad haengt hinterher (blockiert? Akku leer?)"
                          : "rechtes Rad haengt hinterher (blockiert? Akku leer?)")
                  : (left ? "linkes Rad laeuft voraus (Encoder?)" : "rechtes Rad laeuft voraus (Encoder?)"));
    return;
  }

  float pwmL, pwmR;
  if (mv.s < mv.total) {
    // Gleichlauf: Fortschritt beider Räder vergleichen (bei Drehungen mit Vorzeichen der Richtung).
    // Hängt ein Rad mehr zurück als das andere, bekommt es mehr, das andere weniger -> fährt gerade.
    float sgL = kL >= 0 ? 1.0f : -1.0f, sgR = kR >= 0 ? 1.0f : -1.0f;
    float lagDiff = errL * sgL - errR * sgR;  // > 0: links hängt mehr zurück
    float syncL = S_KSYNC * lagDiff * sgL, syncR = -S_KSYNC * lagDiff * sgR;
    pwmL = wheelPwm(errL, mv.integL, mv.v * kL, kL, dt, syncL);
    pwmR = wheelPwm(errR, mv.integR, mv.v * kR, kR, dt, syncR);
  } else {
    if (mv.endPlanMs == 0) mv.endPlanMs = millis();
    bool doneL = wheelSettle(errL, kL, pwmL);
    bool doneR = wheelSettle(errR, kR, pwmR);
    if ((doneL && doneR) || millis() - mv.endPlanMs > SETTLE_MS) {
      finish(true);
      return;
    }
  }
  if (telemetry) {
    Con.printf("T %5lu v%4.0f s%6.1f | L err%6.1f pwm%5.0f | R err%6.1f pwm%5.0f | lenk%5.1f\n",
               (unsigned long)millis(), mv.v, mv.s, errL, pwmL, errR, pwmR, mv.steer);
  }
  setLeft(pwmL);
  setRight(pwmR);
}

void setTelemetry(bool on) { telemetry = on; }
bool telemetryOn() { return telemetry; }

}  // namespace drive
