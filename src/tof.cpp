#include "tof.h"

#include <VL53L0X.h>
#include <Wire.h>

#include "config.h"
#include "console.h"

namespace tof {

namespace {

constexpr uint8_t DEFAULT_ADDR = 0x29;
constexpr uint32_t PC_USB_PERIOD_MS = 60;  // Messabstand am PC-USB (Stromsparen)
constexpr uint8_t NEW_ADDR[COUNT] = {0x30, 0x31, 0x32};
constexpr int XSHUT[COUNT] = {PIN_XSHUT_LEFT, PIN_XSHUT_FRONT, PIN_XSHUT_RIGHT};
const char *const NAMES[COUNT] = {"links", "vorne", "rechts"};

VL53L0X sensor[COUNT];
bool sensorOk[COUNT] = {false, false, false};
int lastMm[COUNT] = {-1, -1, -1};
uint32_t lastMs[COUNT] = {0, 0, 0};
uint32_t counter[COUNT] = {0, 0, 0};

bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Antwortet unter addr wirklich ein VL53L0X? Ein bloßes "Ja" (ACK) reicht nicht: Ist SDA zu
// niedrig, sieht der ESP bei jeder Adresse ein ACK. Deshalb die Chip-Kennung lesen (0xEE).
bool isVl53(uint8_t addr) {
  constexpr uint8_t REG_MODEL_ID = 0xC0, MODEL_ID = 0xEE;
  Wire.beginTransmission(addr);
  Wire.write(REG_MODEL_ID);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  return Wire.read() == MODEL_ID;
}

// Sensor aus dem Reset holen. XSHUT über den internen Pull-up des ESP auf High halten: Nur
// loslassen (INPUT) reicht nicht, ohne Pull-up auf dem Modul schwebt der Pin, der Sensor geht
// irgendwann aus und fällt auf 0x29 zurück. Antwortet er nicht, aktiv auf HIGH legen.
bool wake(int id) {
  pinMode(XSHUT[id], INPUT_PULLUP);
  delay(5);
  if (isVl53(DEFAULT_ADDR)) return true;
  pinMode(XSHUT[id], OUTPUT);
  digitalWrite(XSHUT[id], HIGH);
  delay(5);
  return isVl53(DEFAULT_ADDR);
}

void shutdown(int id) {
  pinMode(XSHUT[id], OUTPUT);
  digitalWrite(XSHUT[id], LOW);
}

int busSda = PIN_I2C_1, busScl = PIN_I2C_2;  // vom ersten Sensor erkannt

void busOpen(int sda, int scl) {
  Wire.begin(sda, scl, 100000);  // 100 kHz: robuster bei langen Kabeln
  Wire.setTimeOut(20);
}

// Findet heraus, ob SDA an PIN_I2C_1 oder PIN_I2C_2 hängt: der erste wache Sensor muss antworten.
bool startBus(int firstId) {
  const int order[2][2] = {{PIN_I2C_1, PIN_I2C_2}, {PIN_I2C_2, PIN_I2C_1}};
  for (auto &pins : order) {
    busOpen(pins[0], pins[1]);
    if (wake(firstId)) {
      busSda = pins[0];
      busScl = pins[1];
      Con.printf("I2C: SDA = GPIO %d, SCL = GPIO %d\n", pins[0], pins[1]);
      return true;
    }
    shutdown(firstId);
    delay(5);
    Wire.end();
  }
  return false;
}

// Fehlersuche für einen Sensor, der nicht antwortet: Versteht er den Bus mit vertauschten
// SDA/SCL? Dann ist er anders verkabelt als der erste Sensor.
bool answersSwapped(int id) {
  Wire.end();
  busOpen(busScl, busSda);
  bool r = wake(id);
  shutdown(id);
  Wire.end();
  busOpen(busSda, busScl);
  return r;
}

// Antwortet ein Sensor, obwohl alle per XSHUT abgeschaltet sind? Dann wirkt XSHUT bei ihm nicht
// (Kabel fehlt, lose oder mit GPIO1 vertauscht). Geprüft wird auch die neue Adresse, die er
// von einem früheren Start noch haben kann. Gibt die gefundene Adresse zurück, sonst 0.
uint8_t awakeWhileOff() {
  for (int i = 0; i < COUNT; i++) shutdown(i);
  delay(5);
  if (isVl53(DEFAULT_ADDR)) return DEFAULT_ADDR;
  for (int i = 0; i < COUNT; i++) {
    if (isVl53(NEW_ADDR[i])) return NEW_ADDR[i];
  }
  return 0;
}

bool initSensor(int id) {
  sensor[id] = VL53L0X();  // frisches Objekt: nach Befehl I hätte es sonst noch die alte Adresse
  VL53L0X &s = sensor[id];
  s.setBus(&Wire);
  s.setTimeout(100);
  if (!s.init()) {
    Con.printf("  init von %s fehlgeschlagen: I2C-Status %u (0 = ok, 2/3 = keine Antwort, 5 = Zeitueberschreitung)%s\n",
                  NAMES[id], s.last_status, s.timeoutOccurred() ? ", Sensor-Timeout" : "");
    return false;
  }
  s.setAddress(NEW_ADDR[id]);
  s.setMeasurementTimingBudget(20000);  // 20 ms pro Messung -> 50 Messungen pro Sekunde
  // Am PC-USB reicht der Strom nicht für drei dauernd messende Sensoren: dann nur alle
  // PC_USB_PERIOD_MS messen (Pause dazwischen spart Laserstrom). Am Akku: ohne Pause.
  s.startContinuous(net::lowPower() ? PC_USB_PERIOD_MS : 0);
  return true;
}

// Ruhepegel von SDA/SCL prüfen. Die Module ziehen beide Leitungen auf ca. 2,8 V hoch; der ESP
// erkennt erst ab ca. 2,5 V sicher High. Liest ein Pin Low, ist die Leitung zu niedrig.
bool checkLevels() {
  pinMode(PIN_I2C_1, INPUT);
  pinMode(PIN_I2C_2, INPUT);
  delay(2);
  int a = digitalRead(PIN_I2C_1), b = digitalRead(PIN_I2C_2);
  if (a && b) {
    Con.println(F("I2C-Ruhepegel: beide High (ok)"));
    return true;
  }
  Con.printf("  WARNUNG: Ruhepegel GPIO %d = %s, GPIO %d = %s (beide muessen High sein, ca. 2,8 V)\n",
                PIN_I2C_1, a ? "High" : "LOW", PIN_I2C_2, b ? "High" : "LOW");
  Con.println(F("  -> Leitung wird heruntergezogen: Sensor defekt, falscher Modul-Pin oder Bruecke nach GND."));
  return false;
}

// Fehlersuche: alle Sensoren wach (XSHUT losgelassen), dann den ganzen Bus in beiden
// Pin-Reihenfolgen absuchen und jede antwortende Adresse ausgeben.
void scanBus() {
  for (int i = 0; i < COUNT; i++) pinMode(XSHUT[i], INPUT_PULLUP);
  delay(10);
  const int order[2][2] = {{PIN_I2C_1, PIN_I2C_2}, {PIN_I2C_2, PIN_I2C_1}};
  for (auto &pins : order) {
    Wire.begin(pins[0], pins[1], 100000);
    Wire.setTimeOut(20);
    Con.printf("  I2C-Suche SDA=%d SCL=%d:", pins[0], pins[1]);
    int found = 0;
    for (uint8_t a = 1; a < 127; a++) {
      if (present(a)) {
        Con.printf(" 0x%02X", a);
        found++;
      }
    }
    Con.println(found ? "" : " nichts");
    if (found > 8) Con.println(F("  -> (fast) jede Adresse antwortet: eine Leitung ist zu niedrig, kein echter Sensor"));
    Wire.end();
  }
  checkLevels();
}

}  // namespace

bool begin(uint8_t mask) {
  Wire.end();  // erlaubt erneuten Aufruf (Befehl I)
  for (int i = 0; i < COUNT; i++) {
    sensorOk[i] = false;
    lastMm[i] = -1;
  }
  // Ruhepegel mit wachen Sensoren prüfen (XSHUT losgelassen), dann alle aus
  for (int i = 0; i < COUNT; i++) pinMode(XSHUT[i], INPUT_PULLUP);
  delay(10);
  checkLevels();
  for (int i = 0; i < COUNT; i++) shutdown(i);
  delay(10);

  // Bus mit dem ersten Sensor erkennen, der antwortet
  int first = -1;
  for (int i = 0; i < COUNT && first < 0; i++) {
    if (startBus(i)) first = i;
  }
  if (first < 0) {
    Con.println(F("VL53L0X: kein Sensor antwortet. SDA/SCL, 3V3, GND und XSHUT pruefen."));
    scanBus();
    for (int i = 0; i < COUNT; i++) shutdown(i);
    return false;
  }

  // Wirkt XSHUT bei allen? Sonst würden Sensoren still vertauscht zugeordnet.
  uint8_t stuck = awakeWhileOff();
  if (stuck != 0) {
    Con.printf("VL53L0X: FEHLER - ein Sensor antwortet unter 0x%02X, obwohl alle per XSHUT aus sind.\n", stuck);
    Con.println(F("  XSHUT wirkt bei ihm nicht: XSHUT-Kabel pruefen (nicht mit GPIO1 verwechseln),"));
    Con.printf("  XSHUT-Pins: links GPIO %d, vorne GPIO %d, rechts GPIO %d. Sensoren bleiben aus.\n",
               PIN_XSHUT_LEFT, PIN_XSHUT_FRONT, PIN_XSHUT_RIGHT);
    return false;
  }
  if (net::lowPower()) {
    Con.printf("Am PC-USB: Sensoren messen nur alle %u ms (Strom sparen). Am Akku: volle Rate.\n",
               (unsigned)PC_USB_PERIOD_MS);
  }
  // Jetzt sind alle aus. Jeden Sensor einzeln wecken, sonst antwortet unter 0x29 womöglich ein
  // anderer, schon wacher Sensor und bekommt die falsche Adresse (falsche Zuordnung).
  bool all = true;
  for (int i = 0; i < COUNT; i++) {
    bool wanted = mask & (1 << i);  // Befehl I <maske>: nur diese Sensoren starten
    bool awake = wanted && wake(i);
    sensorOk[i] = awake && initSensor(i);
    if (!sensorOk[i]) {
      shutdown(i);  // gibt die Adresse 0x29 für die anderen frei
      all = false;
    }
    Con.printf("VL53L0X %-6s (XSHUT GPIO %2d): %s\n", NAMES[i], XSHUT[i],
                  sensorOk[i] ? "OK" : "FEHLT - Kabel und XSHUT pruefen");
    // Nur prüfen, solange noch kein anderer Sensor läuft: Vertauschte Leitungen schicken Datenmüll
    // über den Bus und bringen bereits laufende Sensoren durcheinander.
    bool othersRunning = false;
    for (int j = 0; j < i; j++) othersRunning |= sensorOk[j];
    if (!awake && !othersRunning && answersSwapped(i)) {
      Con.printf("  -> %s antwortet nur mit VERTAUSCHTEN Leitungen: an diesem Sensor SDA und SCL tauschen\n",
                    NAMES[i]);
      Con.printf("     (richtig fuer alle: SDA -> GPIO %d, SCL -> GPIO %d)\n", busSda, busScl);
    }
  }

  // Gegenprobe: Antworten alle unter ihrer neuen Adresse, und ist 0x29 frei? Sonst hat sich ein
  // Sensor zurückgesetzt (XSHUT wackelt, Versorgung bricht ein).
  delay(50);
  for (int i = 0; i < COUNT; i++) {
    if (sensorOk[i] && !isVl53(NEW_ADDR[i])) {
      Con.printf("VL53L0X %s: antwortet nicht mehr unter 0x%02X - hat sich zurueckgesetzt "
                 "(XSHUT-Kabel / Versorgung pruefen)\n", NAMES[i], NEW_ADDR[i]);
      sensorOk[i] = false;
      all = false;
    }
  }
  if (isVl53(DEFAULT_ADDR)) {
    Con.println(F("VL53L0X: unter 0x29 antwortet noch ein Sensor - einer hat sich zurueckgesetzt"));
  }
  return all;
}

// Verkabelungstest: Jeder XSHUT-Pin wird einzeln auf High gelegt (alle anderen Low). Antwortet
// dann ein Sensor unter 0x29, hängt er an diesem Pin.
void xshutTest() {
  for (int i = 0; i < COUNT; i++) sensorOk[i] = false;
  Wire.end();
  busOpen(busSda, busScl);
  Con.printf("XSHUT-Test (SDA %d, SCL %d):\n", busSda, busScl);
  for (int i = 0; i < COUNT; i++) shutdown(i);
  delay(20);
  Con.printf("  alle Low:          Sensor unter 0x29: %s\n", isVl53(DEFAULT_ADDR) ? "JA (XSHUT wirkt nicht!)" : "nein");
  for (int i = 0; i < COUNT; i++) {
    for (int j = 0; j < COUNT; j++) shutdown(j);
    delay(20);
    pinMode(XSHUT[i], OUTPUT);
    digitalWrite(XSHUT[i], HIGH);
    delay(20);
    bool on = isVl53(DEFAULT_ADDR);
    Con.printf("  nur GPIO %2d High (%s): Sensor unter 0x29: %s\n", XSHUT[i], NAMES[i], on ? "JA" : "nein");
  }
  // Kurzschluss zwischen den XSHUT-Leitungen? Einen Pin umschalten, die anderen mitlesen.
  bool shortFound = false;
  for (int i = 0; i < COUNT; i++) {
    for (int j = 0; j < COUNT; j++) {
      if (j != i) pinMode(XSHUT[j], INPUT_PULLDOWN);
    }
    pinMode(XSHUT[i], OUTPUT);
    digitalWrite(XSHUT[i], LOW);
    delay(5);
    bool low[COUNT];
    for (int j = 0; j < COUNT; j++) low[j] = digitalRead(XSHUT[j]);
    digitalWrite(XSHUT[i], HIGH);
    delay(5);
    for (int j = 0; j < COUNT; j++) {
      if (j != i && !low[j] && digitalRead(XSHUT[j])) {
        Con.printf("  KURZSCHLUSS: GPIO %d und GPIO %d sind verbunden!\n", XSHUT[i], XSHUT[j]);
        shortFound = true;
      }
    }
  }
  if (!shortFound) Con.println(F("  keine Verbindung zwischen den XSHUT-Leitungen (gut)"));
  for (int i = 0; i < COUNT; i++) shutdown(i);
  Con.println(F("  Sensoren sind jetzt aus, mit I neu starten."));
}

void update() {
  for (int i = 0; i < COUNT; i++) {
    if (!sensorOk[i]) continue;
    VL53L0X &s = sensor[i];
    // Nur lesen, wenn eine neue Messung fertig ist, sonst würde readRange... warten
    if ((s.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) continue;
    // Status 11 = gültige Messung. Alles andere (zu weit weg, Signal zu schwach) verwerfen,
    // sonst sieht der Roboter Phantom-Wände.
    uint8_t status = (s.readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
    uint16_t value = s.readRangeContinuousMillimeters();
    bool valid = status == 11 && !s.timeoutOccurred() && value > 0 && value < 2000;
    lastMm[i] = valid ? value : -1;
    lastMs[i] = millis();
    counter[i]++;
  }
}

bool ok(int id) { return sensorOk[id]; }
int mm(int id) { return lastMm[id]; }
bool fresh(int id, uint32_t maxAgeMs) { return sensorOk[id] && millis() - lastMs[id] <= maxAgeMs; }
uint32_t seq(int id) { return counter[id]; }
const char *name(int id) { return NAMES[id]; }

}  // namespace tof
