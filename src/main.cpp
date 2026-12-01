/*
 * Maze-Roboter – erste Labyrinthfahrt
 * ESP32-S3 + TB6612FNG + 2x GA12-N20 mit Encoder + 3x VL53L0X (links, vorne, rechts)
 *
 * Der Roboter fährt Zelle für Zelle durch das Labyrinth und merkt sich jede Zelle (Tiefensuche):
 * Lücke links/rechts -> hinein, sonst geradeaus; Sackgasse -> zurück bis zur Abzweigung und
 * dort in der ursprünglichen Fahrtrichtung weiter.
 * Ist alles Erreichbare erkundet und er wieder am Start, hält er an.
 * Auf den Geraden hält ihn ein Regler über die seitlichen Sensoren mittig im Gang,
 * an einer Frontwand richtet er seinen Abstand aus.
 *
 * Bedienung mit den Tastern:
 *   MODUS (GPIO 2) wechselt die Betriebsart, die RGB-LED zeigt sie an:
 *     grün    = Labyrinth erkunden
 *     türkis  = Demo: vorwärts, rückwärts, links drehen, zurück, rechts drehen, zurück
 *     gelb    = Sensortest (Abstände im Serial Monitor)
 *     lila    = Kalibrieren in 3 Schritten, jeweils START drücken:
 *               1. linkes Rad an die linke Wand  2. rechtes Rad an die rechte Wand
 *               3. Radachse in die Zellmitte (Wände links, vorne, rechts)
 *   START (GPIO 1) startet die gewählte Betriebsart. Während der Fahrt: START = Stopp.
 *   Fahrt startet 2 s nach dem Drücken (LED blinkt), damit die Hand weg ist.
 *
 * Serial Monitor (115200 Baud): H = Hilfe, jede Eingabe während der Fahrt = Stopp.
 */

#include <Arduino.h>
#include <Preferences.h>

#include "config.h"
#include "console.h"
#include "drive.h"
#include "tof.h"

// ============================ Betriebsarten und LED ============================
enum Mode { MODE_MAZE, MODE_DEMO, MODE_SENSORS, MODE_CALIBRATE, MODE_COUNT };
const char *const MODE_NAMES[MODE_COUNT] = {"Labyrinth erkunden", "Demo-Fahrt", "Sensortest",
                                            "Kalibrieren (3 Schritte)"};
const uint8_t MODE_COLORS[MODE_COUNT][3] = {{0, 40, 0}, {0, 30, 30}, {40, 30, 0}, {30, 0, 40}};
Mode mode = MODE_MAZE;

void led(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PIN_STATUS_LED, r, g, b);
#else
  neopixelWrite(PIN_STATUS_LED, r, g, b);
#endif
}

void ledMode() { led(MODE_COLORS[mode][0], MODE_COLORS[mode][1], MODE_COLORS[mode][2]); }

// ============================ Kalibrierwerte (bleiben gespeichert) ============================
Preferences prefs;
float centerLeft = DEFAULT_CENTER_LEFT_MM;    // Abstand linker Sensor -> Wand, wenn mittig
float centerRight = DEFAULT_CENTER_RIGHT_MM;  // Abstand rechter Sensor -> Wand, wenn mittig
float frontStop = DEFAULT_FRONT_STOP_MM;      // Abstand vorne -> Wand in Zellmitte
float wheelLeft = DEFAULT_WHEEL_AT_WALL_MM;   // linker Sensor, wenn das linke Rad an der Wand steht
float wheelRight = DEFAULT_WHEEL_AT_WALL_MM;  // rechter Sensor, wenn das rechte Rad an der Wand steht
// Mindestabstand je Seite: Rad an der Wand + WALL_CLEARANCE_MM
float sideMinLeft() { return wheelLeft + WALL_CLEARANCE_MM; }
float sideMinRight() { return wheelRight + WALL_CLEARANCE_MM; }

void loadCalibration() {
  prefs.begin("maze", true);
  centerLeft = prefs.getFloat("cl", DEFAULT_CENTER_LEFT_MM);
  centerRight = prefs.getFloat("cr", DEFAULT_CENTER_RIGHT_MM);
  frontStop = prefs.getFloat("fs", DEFAULT_FRONT_STOP_MM);
  wheelLeft = prefs.getFloat("wl", DEFAULT_WHEEL_AT_WALL_MM);
  wheelRight = prefs.getFloat("wr", DEFAULT_WHEEL_AT_WALL_MM);
  prefs.end();
}

void saveCalibration() {
  prefs.begin("maze", false);
  prefs.putFloat("cl", centerLeft);
  prefs.putFloat("cr", centerRight);
  prefs.putFloat("fs", frontStop);
  prefs.putFloat("wl", wheelLeft);
  prefs.putFloat("wr", wheelRight);
  prefs.end();
}

// ============================ Wände ============================
struct Walls {
  bool left, front, right;
};

bool sideWall(int id) {
  int d = tof::mm(id);
  return tof::fresh(id, TOF_MAX_AGE_MS) && d >= 0 && d < SIDE_WALL_MM;
}

bool frontWall() {
  int d = tof::mm(tof::FRONT);
  return tof::fresh(tof::FRONT, TOF_MAX_AGE_MS) && d >= 0 && d < FRONT_WALL_MM;
}

Walls readWalls() { return {sideWall(tof::LEFT), frontWall(), sideWall(tof::RIGHT)}; }

// ============================ Wandregler ============================
// Seitlicher Versatz e (mm, > 0 = zu weit rechts -> nach links lenken), daraus Lenkung in rad/s.
// Wird nur bei neuen Messwerten neu berechnet, sonst wäre die Ableitung nur Rauschen.
struct WallSteer {
  uint32_t seqL = 0, seqR = 0, lastMs = 0;
  int lastSource = -1;      // 0 = keine Wand, 1 = links, 2 = rechts, 3 = beide
  float eF = 0, ePrev = 0, dF = 0, omega = 0;
  bool hasPrev = false;
} ws;

void wallSteerReset() {
  ws = WallSteer();
  ws.seqL = tof::seq(tof::LEFT);
  ws.seqR = tof::seq(tof::RIGHT);
}

float angleError();  // Winkel zum Labyrinth (rad, + = nach links verdreht), siehe unten

float wallSteerUpdate() {
  uint32_t sl = tof::seq(tof::LEFT), sr = tof::seq(tof::RIGHT);
  if (sl == ws.seqL && sr == ws.seqR) return ws.omega;
  ws.seqL = sl;
  ws.seqR = sr;

  bool l = sideWall(tof::LEFT), r = sideWall(tof::RIGHT);
  int source = (l ? 1 : 0) + (r ? 2 : 0);
  float e = 0;
  if (l && r) {
    e = ((tof::mm(tof::LEFT) - centerLeft) - (tof::mm(tof::RIGHT) - centerRight)) / 2.0f;
  } else if (l) {
    e = tof::mm(tof::LEFT) - centerLeft;
  } else if (r) {
    e = centerRight - tof::mm(tof::RIGHT);
  }
  // Rad näher als WALL_CLEARANCE_MM an der Wand (aus der Kalibrierung): größeren Wunschwinkel erlauben
  bool tooClose = (l && tof::mm(tof::LEFT) < sideMinLeft()) || (r && tof::mm(tof::RIGHT) < sideMinRight());

  // Versatz leicht glätten (Sensorrauschen), bei Wandwechsel neu beginnen
  if (source != ws.lastSource) ws.hasPrev = false;
  ws.lastSource = source;
  if (source == 0) {
    ws.eF = 0;
  } else if (!ws.hasPrev) {
    ws.eF = e;
  } else {
    ws.eF += 0.5f * (e - ws.eF);
  }
  ws.hasPrev = (source != 0);

  // Wunschwinkel: zur Gangmitte hin, klein und begrenzt -> läuft sanft ein, ohne überzuschwingen.
  // Ohne Wand: Wunschwinkel 0 = Richtung halten.
  float thetaMax = (tooClose ? WALL_THETA_CLOSE : WALL_THETA_MAX) * DEG_TO_RAD;
  float thetaWant = constrain(WALL_KE * ws.eF, -thetaMax, thetaMax);
  // Tatsächlicher Winkel zum Gang aus den Encodern (an jeder Wand nachgeführt, rauscht nicht)
  float theta = angleError();
  ws.omega = constrain(WALL_KTHETA * (thetaWant - theta), -W_MAX, W_MAX);
  return ws.omega;
}

// ============================ Labyrinthfahrt ============================
enum RunState { IDLE, COUNTDOWN, START_MOVE, SENSE, ALIGN, TURN, FORWARD };
RunState state = IDLE;
uint32_t stateMs = 0;
uint32_t senseSeq[tof::COUNT];
Walls walls;
float pendingTurn = 0;  // Drehung nach dem Ausrichten

int posX = 0, posY = 0, heading = 0;  // Zelle und Richtung (0 = N, 1 = O, 2 = S, 3 = W)
int cellsDriven = 0;
const char HEADING_CHAR[4] = {'N', 'O', 'S', 'W'};

void setState(RunState s) {
  state = s;
  stateMs = millis();
}

void stopRun(const char *reason) {
  drive::disable();
  setState(IDLE);
  Con.printf("== Stopp: %s (%d Zellen gefahren)\n", reason, cellsDriven);
  ledMode();
}

// ============================ Winkel zum Labyrinth ============================
// phi = Drehwinkel laut Encodern (rad, + = links), psi = Soll-Richtung (Summe der befohlenen
// 90°-Drehungen). Der Winkelfehler zum Labyrinth ist phi - psi - phiOffset. phiOffset wird bei jeder
// Fahrt an einer Wand aus dem Verlauf des Seitenabstands neu bestimmt, das gleicht auch Schlupf und
// ungenaue Drehungen aus.
float psi = 0, phiOffset = 0;

float encoderPhi() {
  long cl, cr;
  drive::counts(cl, cr);
  return (cr - cl) * MM_PER_COUNT / TRACK_WIDTH_MM;
}
float angleError() { return encoderPhi() - psi - phiOffset; }  // rad, + = zu weit links gedreht

// Messpunkte einer Seitenwand während der Geradeausfahrt: Weg s, Abstand d, Encoderwinkel phi
struct WallSample { float s, d, phi; };
constexpr int FIT_MAX = 32;
struct WallTrack {
  WallSample p[FIT_MAX];
  int n = 0;
  uint32_t seq = 0;
} trackL, trackR;
long fwdStartL = 0, fwdStartR = 0;

float forwardS() {
  long cl, cr;
  drive::counts(cl, cr);
  return ((cl - fwdStartL) + (cr - fwdStartR)) * 0.5f * MM_PER_COUNT;
}

// Neue Messung einer Seite speichern. Lücke in der Wand -> neu beginnen (nur Wand am Stück zählt).
void trackSample(WallTrack &t, int id) {
  uint32_t q = tof::seq(id);
  if (q == t.seq) return;
  t.seq = q;
  if (!sideWall(id)) {
    t.n = 0;
    return;
  }
  if (t.n == FIT_MAX) {
    memmove(t.p, t.p + 1, sizeof(WallSample) * (FIT_MAX - 1));
    t.n--;
  }
  t.p[t.n++] = {forwardS(), (float)tof::mm(id), encoderPhi()};
}

// Ausgleichsgerade d(s) über die letzten FIT_WINDOW_MM: Steigung = Winkel zur Wand.
// sign: links +1 (Abstand nimmt ab, wenn er nach links dreht), rechts -1. Liefert false ohne Messung.
bool fitAngle(const WallTrack &t, float sEnd, float sign, float &theta, float &phiMean) {
  float ss = 0, sd = 0, sss = 0, ssd = 0, sp = 0, sMin = 1e9, sMax = -1e9;
  int n = 0;
  for (int i = 0; i < t.n; i++) {
    if (t.p[i].s < sEnd - FIT_WINDOW_MM) continue;
    ss += t.p[i].s;
    sd += t.p[i].d;
    sss += t.p[i].s * t.p[i].s;
    ssd += t.p[i].s * t.p[i].d;
    sp += t.p[i].phi;
    sMin = min(sMin, t.p[i].s);
    sMax = max(sMax, t.p[i].s);
    n++;
  }
  if (n < 6 || sMax - sMin < FIT_MIN_SPAN_MM) return false;
  float den = n * sss - ss * ss;
  if (den <= 0) return false;
  float slope = (n * ssd - ss * sd) / den;
  theta = -sign * atanf(slope);  // links: Abstand wird kleiner -> nach links gedreht (theta > 0)
  phiMean = sp / n;
  return fabsf(theta) < ANGLE_MAX_DEG * DEG_TO_RAD;
}

// Nach einer Geradeausfahrt: Winkel aus beiden Wänden schätzen und phiOffset nachführen
float lastMeasuredDeg = NAN;
void updateAngleFromWalls() {
  float sEnd = forwardS(), phiEnd = encoderPhi();
  float sum = 0;
  int cnt = 0;
  float th, pm;
  // Winkel am Ende = Mittelwert im Fenster + Drehung seitdem (laut Encoder)
  if (fitAngle(trackL, sEnd, +1, th, pm)) { sum += th + (phiEnd - pm); cnt++; }
  if (fitAngle(trackR, sEnd, -1, th, pm)) { sum += th + (phiEnd - pm); cnt++; }
  lastMeasuredDeg = NAN;
  if (cnt == 0) return;
  float thetaEnd = sum / cnt;
  lastMeasuredDeg = thetaEnd * RAD_TO_DEG;
  float offsetMeas = phiEnd - psi - thetaEnd;
  phiOffset += 0.7f * (offsetMeas - phiOffset);  // Messung stark gewichten, Ausreißer dämpfen
}

// Wanderkennung in der Zellmitte: Jeder Sensor liefert mehrere Messungen, die Mehrheit entscheidet.
// Ungültige Messungen (-1) zählen nicht: Ein einzelner Ausreißer darf keine Lücke vortäuschen.
int voteWall[tof::COUNT], voteOpen[tof::COUNT], voteN[tof::COUNT];

void startSense() {
  for (int i = 0; i < tof::COUNT; i++) {
    senseSeq[i] = tof::seq(i);
    voteWall[i] = voteOpen[i] = voteN[i] = 0;
  }
  setState(SENSE);
}

// Neue Messungen einsammeln. true, wenn jeder Sensor genug neue Messungen geliefert hat.
bool collectVotes() {
  bool done = true;
  for (int i = 0; i < tof::COUNT; i++) {
    if (tof::seq(i) != senseSeq[i]) {
      senseSeq[i] = tof::seq(i);
      voteN[i]++;
      int d = tof::mm(i);
      int limit = (i == tof::FRONT) ? FRONT_WALL_MM : SIDE_WALL_MM;
      if (d >= 0) (d < limit ? voteWall : voteOpen)[i]++;
    }
    done &= voteN[i] >= SENSE_SAMPLES;
  }
  return done;
}

// Wand, wenn die gültigen Messungen mehrheitlich eine Wand zeigen. Keine gültige Messung = offen.
bool votedWall(int i) { return voteWall[i] > voteOpen[i]; }

void startForward() {
  wallSteerReset();
  trackL.n = trackR.n = 0;
  trackL.seq = tof::seq(tof::LEFT);
  trackR.seq = tof::seq(tof::RIGHT);
  drive::counts(fwdStartL, fwdStartR);
  if (!drive::straight(CELL_MM, EXPLORE_SPEED, true)) {
    stopRun("Start der Geradeausfahrt fehlgeschlagen");
    return;
  }
  setState(FORWARD);
}

// nominal: 0 / ±90 / 180 Grad laut Entscheidung, fix: kleine Winkelkorrektur (Grad, + = links)
void startTurn(float nominal, float fix) {
  if (nominal == 0 && fix == 0) {
    startForward();
    return;
  }
  if (!drive::turn(nominal + fix, TURN_SPEED)) {
    stopRun("Start der Drehung fehlgeschlagen");
    return;
  }
  int quarter = (int)lroundf(nominal / 90.0f);  // + = links
  heading = (heading - quarter + 8) % 4;
  psi += quarter * HALF_PI;
  setState(TURN);
}

float pendingFix = 0;  // Winkelkorrektur für die nächste Drehung
float errDeg = 0;      // aktueller Winkelfehler zum Labyrinth (Grad, + = nach links verdreht)

// ============================ Labyrinth-Gedächtnis und Entscheidung ============================
// Erkunden mit Tiefensuche (Trémaux): Der Roboter merkt sich jede besuchte Zelle und den Weg
// dorthin. Pro Zelle:
//   1. Lücke links/rechts unerkundet -> sofort hinein (beide offen: Seite mit mehr Abstand)
//   2. sonst geradeaus, wenn vorne frei
//   3. Wand vorne, keine Lücke -> umdrehen, eigenen Weg zurück bis zur Abzweigung
//   4. an der Abzweigung wieder in die ursprüngliche Fahrtrichtung abbiegen (sonst andere offene)
//   5. zurück am Start und nichts Unbekanntes -> Labyrinth vollständig erkundet, Stopp
// So fährt er nie im Kreis und erreicht jede erreichbare Zelle.
// Richtungen absolut: 0 = N (y+1), 1 = O (x+1), 2 = S (y-1), 3 = W (x-1). Start = (0,0) Richtung N.
constexpr int MAP_N = 33;                  // Platz für 16 Zellen in jede Richtung vom Start
constexpr int MAP_ORIGIN = MAP_N / 2;
constexpr int DX[4] = {0, 1, 0, -1};
constexpr int DY[4] = {1, 0, -1, 0};
bool visited[MAP_N][MAP_N];
uint8_t wallBits[MAP_N][MAP_N];            // Bit d = Wand in Richtung d (nur für besuchte Zellen)
uint8_t arriveDir[MAP_N][MAP_N];           // Fahrtrichtung beim ersten Erreichen der Zelle
uint8_t pathDir[MAP_N * MAP_N];            // gefahrene Richtungen, für den Rückweg
int pathLen = 0;

void mapReset() {
  memset(visited, 0, sizeof(visited));
  memset(wallBits, 0, sizeof(wallBits));
  memset(arriveDir, 0, sizeof(arriveDir));
  pathLen = 0;
}

bool inMap(int x, int y) {
  return abs(x) <= MAP_ORIGIN && abs(y) <= MAP_ORIGIN;
}
bool &visitedAt(int x, int y) { return visited[x + MAP_ORIGIN][y + MAP_ORIGIN]; }
uint8_t &wallsAt(int x, int y) { return wallBits[x + MAP_ORIGIN][y + MAP_ORIGIN]; }
uint8_t &arriveDirAt(int x, int y) { return arriveDir[x + MAP_ORIGIN][y + MAP_ORIGIN]; }

// Richtung d von der aktuellen Zelle aus: offen und die Nachbarzelle noch nicht besucht?
bool unexplored(int d) {
  if (wallsAt(posX, posY) & (1 << d)) return false;
  int nx = posX + DX[d], ny = posY + DY[d];
  return inMap(nx, ny) && !visitedAt(nx, ny);
}

// Liefert die absolute Richtung für den nächsten Schritt, -1 = fertig erkundet.
// back = true, wenn es ein Schritt auf dem Rückweg ist.
// Ohne Karte (USE_MAP = false): rechts offen -> rechts, sonst links offen -> links,
// sonst vorne frei -> geradeaus, sonst (Sackgasse) umdrehen.
int reactiveDir(const Walls &w) {
  if (!w.right) return (heading + 1) % 4;
  if (!w.left) return (heading + 3) % 4;
  if (!w.front) return heading;
  return (heading + 2) % 4;
}

int decideDir(const Walls &w, bool &back) {
  if (!USE_MAP) {
    back = false;
    return reactiveDir(w);
  }
  int left = (heading + 3) % 4, right = (heading + 1) % 4, rear = (heading + 2) % 4;
  bool firstVisit = !visitedAt(posX, posY);
  // Beim ersten Besuch: Wände eintragen und die ursprüngliche Fahrtrichtung merken
  // (hinten ist der Weg, auf dem er gekommen ist; in der Startzelle gilt hinten als Wand)
  uint8_t &wb = wallsAt(posX, posY);
  if (firstVisit) {
    wb = 0;
    if (w.front) wb |= 1 << heading;
    if (w.left) wb |= 1 << left;
    if (w.right) wb |= 1 << right;
    if (pathLen == 0) wb |= 1 << rear;
    visitedAt(posX, posY) = true;
    arriveDirAt(posX, posY) = heading;
  }
  back = false;

  if (firstVisit) {
    // 1. Lücke links/rechts -> sofort hinein. Beide offen: die Seite mit mehr Abstand,
    //    bei Gleichstand (beide außer Reichweite) rechts.
    bool l = unexplored(left), r = unexplored(right);
    if (l && r) {
      int dl = tof::mm(tof::LEFT), dr = tof::mm(tof::RIGHT);
      if (dl < 0) dl = 9999;  // nichts in Reichweite = ganz offen
      if (dr < 0) dr = 9999;
      if (dl == dr) return right;  // Gleichstand: rechts
      return dl > dr ? left : right;
    }
    if (l) return left;
    if (r) return right;
    // 2. sonst geradeaus, wenn vorne frei
    if (unexplored(heading)) return heading;
  } else {
    // Zurück an einer Abzweigung: wieder in die ursprüngliche Fahrtrichtung abbiegen,
    // sonst eine andere noch offene Richtung
    int orig = arriveDirAt(posX, posY);
    if (unexplored(orig)) return orig;
    if (unexplored(left)) return left;
    if (unexplored(right)) return right;
    if (unexplored(heading)) return heading;
  }
  if (unexplored(rear)) return rear;  // nur möglich in der Startzelle, falls hinten offen wäre

  // 3. Sackgasse / alles bekannt: umdrehen und den eigenen Weg zurück
  if (pathLen == 0) return -1;        // am Start, nichts Unbekanntes mehr
  back = true;
  return (pathDir[pathLen - 1] + 2) % 4;
}

// Absolute Richtung -> Drehwinkel (+ = links)
float turnFor(int dir) {
  switch ((dir - heading + 4) % 4) {
    case 1: return -90;
    case 2: return 180;
    case 3: return 90;
    default: return 0;
  }
}

void startRun() {
  if (!tof::ok(tof::LEFT) || !tof::ok(tof::FRONT) || !tof::ok(tof::RIGHT)) {
    Con.println(F("Nicht alle Abstandssensoren laufen -> Labyrinthfahrt nicht moeglich"));
    led(60, 0, 0);
    return;
  }
  posX = posY = heading = 0;
  cellsDriven = 0;
  mapReset();
  drive::enable();
  psi = 0;
  phiOffset = encoderPhi();  // Annahme: steht beim Start gerade in der Zelle
  lastMeasuredDeg = NAN;
  pendingFix = 0;
  Con.printf("== %s startet in %.1f s. Stopp: START-Taster oder Eingabe\n", MODE_NAMES[mode],
                START_DELAY_MS / 1000.0f);
  setState(COUNTDOWN);
}

void runUpdate() {
  switch (state) {
    case IDLE:
      break;

    case COUNTDOWN:
      led(((millis() / 250) % 2) ? 40 : 0, ((millis() / 250) % 2) ? 40 : 0, ((millis() / 250) % 2) ? 40 : 0);
      if (millis() - stateMs >= START_DELAY_MS) {
        led(20, 20, 20);
        // Erst in die echte Zellmitte vorfahren (Startversatz), dann erkunden
        if (START_OFFSET_MM > 0) {
          wallSteerReset();
          if (drive::straight(START_OFFSET_MM, ALIGN_SPEED, false)) {
            setState(START_MOVE);
            break;
          }
        }
        startSense();
      }
      break;

    case START_MOVE:
      if (drive::busy()) break;
      if (!drive::lastOk()) {
        stopRun("Vorfahren zur Zellmitte abgebrochen");
        break;
      }
      startSense();
      break;

    case SENSE: {
      // Auf neue Messungen aller drei Sensoren warten (der Roboter steht in der Zellmitte)
      bool enough = collectVotes();
      if (!enough && millis() - stateMs < 400) break;
      if (!enough) {
        stopRun("Abstandssensoren liefern keine neuen Werte");
        break;
      }
      walls = {votedWall(tof::LEFT), votedWall(tof::FRONT), votedWall(tof::RIGHT)};
      bool back;
      int dir = decideDir(walls, back);
      if (dir < 0) {
        stopRun("Labyrinth vollstaendig erkundet, zurueck am Start");
        break;
      }
      pendingTurn = turnFor(dir);
      // Schräg stehen? Fehler zum Labyrinth gleich mit der nächsten Drehung ausgleichen
      {
        errDeg = angleError() * RAD_TO_DEG;
        pendingFix = (fabsf(errDeg) >= ANGLE_FIX_DEG) ? constrain(-errDeg, -ANGLE_MAX_DEG, ANGLE_MAX_DEG) : 0;
      }
      // Weg merken: vorwärts = Richtung anhängen, Rückweg = letzten Schritt entfernen
      if (USE_MAP) {
        if (back) {
          pathLen--;
        } else {
          pathDir[pathLen++] = dir;
        }
      }
      Con.printf("Zelle (%d,%d) %c | L %4d  V %4d  R %4d mm | Waende %c%c%c | Winkel %+5.1f%s | -> %s%s\n",
                    posX, posY, HEADING_CHAR[heading], tof::mm(tof::LEFT), tof::mm(tof::FRONT),
                    tof::mm(tof::RIGHT), walls.left ? 'L' : '-', walls.front ? 'V' : '-',
                    walls.right ? 'R' : '-', errDeg, isnan(lastMeasuredDeg) ? " (geschaetzt)" : "",
                    pendingTurn == 0 ? "geradeaus" : pendingTurn > 0 ? (pendingTurn > 90 ? "umdrehen" : "links")
                                                                     : "rechts",
                    back ? " (zurueck, hier alles bekannt)" : "");
      if (pendingFix != 0) Con.printf("   Korrektur: %+.1f Grad drehen\n", pendingFix);
      // Frontwand: erst den Abstand korrigieren, dann drehen (gleicht Fehler der Encoder aus)
      float err = tof::mm(tof::FRONT) - frontStop;
      if (walls.front && fabsf(err) > ALIGN_TOL_MM && fabsf(err) < 40.0f && drive::straight(err, ALIGN_SPEED, false)) {
        setState(ALIGN);
      } else {
        startTurn(pendingTurn, pendingFix);
      }
      break;
    }

    case ALIGN:
      if (drive::busy()) break;
      if (!drive::lastOk()) {
        stopRun("Ausrichten abgebrochen");
        break;
      }
      startTurn(pendingTurn, pendingFix);
      break;

    case TURN:
      if (drive::busy()) break;
      if (!drive::lastOk()) {
        stopRun("Drehung abgebrochen");
        break;
      }
      startForward();
      break;

    case FORWARD:
      if (drive::busy()) {
        trackSample(trackL, tof::LEFT);   // Seitenabstände für die Winkelmessung sammeln
        trackSample(trackR, tof::RIGHT);
        // Frontwand in Sicht: genau in der Zellmitte vor ihr anhalten
        int d = tof::mm(tof::FRONT);
        if (d >= 0 && d < FRONT_USE_MM && tof::fresh(tof::FRONT, TOF_MAX_AGE_MS)) {
          float byWall = d - frontStop;
          if (byWall < drive::remaining()) drive::shortenTo(byWall);
        }
        break;
      }
      if (!drive::lastOk()) {
        stopRun("Geradeausfahrt abgebrochen");
        break;
      }
      updateAngleFromWalls();  // wie schräg stand er an den Wänden?
      cellsDriven++;
      posX += DX[heading];
      posY += DY[heading];
      if (!inMap(posX, posY)) {
        stopRun("Labyrinth groesser als die Karte (MAP_N in main.cpp)");
        break;
      }
      startSense();
      break;
  }
}

// ============================ Sensortest und Kalibrieren ============================
bool sensorLive = false;

void printSensors() {
  Walls w = readWalls();
  Con.printf("L %4d mm | V %4d mm | R %4d mm   Waende: %c %c %c\n", tof::mm(tof::LEFT), tof::mm(tof::FRONT),
                tof::mm(tof::RIGHT), w.left ? 'L' : '-', w.front ? 'V' : '-', w.right ? 'R' : '-');
}

// Mittelwert aus bis zu 20 Messungen je Sensor (max. 1,5 s). n[i] = Anzahl gültiger Messungen.
void measureAvg(float avg[tof::COUNT], int n[tof::COUNT]) {
  float sum[tof::COUNT] = {0, 0, 0};
  uint32_t last[tof::COUNT];
  for (int i = 0; i < tof::COUNT; i++) {
    n[i] = 0;
    last[i] = tof::seq(i);
  }
  uint32_t t0 = millis();
  while (millis() - t0 < 1500 && (n[0] < 20 || n[1] < 20 || n[2] < 20)) {
    tof::update();
    for (int i = 0; i < tof::COUNT; i++) {
      if (tof::seq(i) != last[i]) {
        last[i] = tof::seq(i);
        if (tof::mm(i) >= 0 && n[i] < 20) {
          sum[i] += tof::mm(i);
          n[i]++;
        }
      }
    }
  }
  for (int i = 0; i < tof::COUNT; i++) avg[i] = n[i] ? sum[i] / n[i] : -1;
}

// Kalibrieren in 3 Schritten, jeder Aufruf (START oder C) misst den aktuellen Schritt:
//   1. linkes Rad an der linken Wand   -> Sensorabstand, wenn das Rad die Wand berührt
//   2. rechtes Rad an der rechten Wand -> dasselbe rechts
//   3. Radachse in der Zellmitte (Wände links, vorne, rechts) -> Mittenabstände und Frontwand
int calStep = 0;
const char *const CAL_HINT[3] = {
    "Schritt 1/3: Roboter gerade mit dem LINKEN Rad an die linke Wand stellen, dann START (oder C)",
    "Schritt 2/3: Roboter gerade mit dem RECHTEN Rad an die rechte Wand stellen, dann START (oder C)",
    "Schritt 3/3: Radachse in die Zellmitte stellen (Waende links, vorne, rechts), dann START (oder C)"};

void calibrateHint() { Con.println(CAL_HINT[calStep]); }

void calibrate() {
  float avg[tof::COUNT];
  int n[tof::COUNT];
  Con.printf("Kalibrieren %d/3: messe ...\n", calStep + 1);
  measureAvg(avg, n);
  switch (calStep) {
    case 0:
      if (n[tof::LEFT] < 10) {
        Con.println(F("Linker Sensor misst nichts. Steht das linke Rad an der Wand?"));
        led(60, 0, 0);
        return;
      }
      wheelLeft = avg[tof::LEFT];
      Con.printf("  links: Rad an der Wand = Sensor %.0f mm\n", wheelLeft);
      break;
    case 1:
      if (n[tof::RIGHT] < 10) {
        Con.println(F("Rechter Sensor misst nichts. Steht das rechte Rad an der Wand?"));
        led(60, 0, 0);
        return;
      }
      wheelRight = avg[tof::RIGHT];
      Con.printf("  rechts: Rad an der Wand = Sensor %.0f mm\n", wheelRight);
      break;
    default:
      if (n[0] < 10 || n[1] < 10 || n[2] < 10) {
        Con.println(F("Zu wenige gueltige Messungen. Stehen links, vorne und rechts Waende?"));
        led(60, 0, 0);
        return;
      }
      centerLeft = avg[tof::LEFT];
      frontStop = avg[tof::FRONT];
      centerRight = avg[tof::RIGHT];
      saveCalibration();
      Con.printf("Gespeichert: Mitte links %.0f / rechts %.0f mm, Frontwand %.0f mm | Rad an Wand: links %.0f,"
                 " rechts %.0f mm\n", centerLeft, centerRight, frontStop, wheelLeft, wheelRight);
      Con.printf("  Spielraum bis %.0f mm Radabstand zur Wand: links %.0f mm, rechts %.0f mm\n", WALL_CLEARANCE_MM,
                 centerLeft - sideMinLeft(), centerRight - sideMinRight());
      if (centerLeft <= sideMinLeft() || centerRight <= sideMinRight()) {
        Con.println(F("  Achtung: In der Mitte ist schon weniger Platz als der Mindestabstand - Werte pruefen!"));
      }
      if (centerLeft > SIDE_WALL_MM - 15 || centerRight > SIDE_WALL_MM - 15 || frontStop > FRONT_WALL_MM - 15) {
        Con.println(F("  Achtung: Werte liegen nah an der Wand-Schwelle. SIDE_WALL_MM/FRONT_WALL_MM pruefen."));
      }
      calStep = 0;
      ledMode();
      Con.println(F("Kalibrieren fertig. Fuer einen neuen Durchgang wieder bei Schritt 1:"));
      calibrateHint();
      return;
  }
  calStep++;
  ledMode();
  calibrateHint();
}

// ============================ Demo-Fahrt ============================
// Kurzes Vorführprogramm: Schritt für Schritt, mit kurzer Pause dazwischen. Braucht keine Sensoren.
struct DemoStep {
  bool turn;         // false = geradeaus (mm, < 0 rückwärts), true = drehen (Grad, + = links)
  float value;
  const char *text;
};
const DemoStep DEMO[] = {
    {false, CELL_MM, "vorwaerts (1 Zelle)"},
    {false, -CELL_MM, "rueckwaerts (1 Zelle)"},
    {true, 90, "links drehen (90 Grad)"},
    {true, -90, "zurueckdrehen"},
    {true, -90, "rechts drehen (90 Grad)"},
    {true, 90, "zurueckdrehen"},
};
constexpr int DEMO_STEPS = sizeof(DEMO) / sizeof(DEMO[0]);
constexpr uint32_t DEMO_PAUSE_MS = 600;
int demoIdx = -1;          // -1 = Demo läuft nicht
bool demoMoving = false;
uint32_t demoWaitMs = 0;

bool demoActive() { return demoIdx >= 0; }

void stopDemo(const char *reason) {
  if (!demoActive()) return;
  drive::disable();
  demoIdx = -1;
  demoMoving = false;
  Con.printf("== Demo: %s\n", reason);
  ledMode();
}

void startDemo() {
  drive::enable();
  demoIdx = 0;
  demoMoving = false;
  demoWaitMs = millis() + START_DELAY_MS;  // Zeit, die Hand wegzunehmen
  Con.printf("== Demo startet in %.1f s (%d Schritte). Stopp: START-Taster oder Eingabe\n",
             START_DELAY_MS / 1000.0f, DEMO_STEPS);
}

// Im Regeltakt aufrufen
void demoUpdate() {
  if (!demoActive()) return;
  if (demoMoving) {
    if (drive::busy()) return;
    demoMoving = false;
    if (!drive::lastOk()) {
      stopDemo("abgebrochen (Rad blockiert?)");
      return;
    }
    demoIdx++;
    if (demoIdx >= DEMO_STEPS) {
      stopDemo("fertig");
      return;
    }
    demoWaitMs = millis() + DEMO_PAUSE_MS;
    return;
  }
  // Pause: LED blinkt
  bool on = (millis() / 250) % 2;
  led(0, on ? 30 : 0, on ? 30 : 0);
  if ((int32_t)(millis() - demoWaitMs) < 0) return;
  const DemoStep &st = DEMO[demoIdx];
  Con.printf("Demo %d/%d: %s\n", demoIdx + 1, DEMO_STEPS, st.text);
  led(0, 30, 30);
  bool ok = st.turn ? drive::turn(st.value, TURN_SPEED) : drive::straight(st.value, EXPLORE_SPEED, false);
  if (!ok) {
    stopDemo("Schritt konnte nicht gestartet werden");
    return;
  }
  demoMoving = true;
}

// ============================ Taster ============================
struct Button {
  int pin;
  bool lastRead = HIGH, stable = HIGH;
  uint32_t changedMs = 0;
  explicit Button(int p) : pin(p) {}
  // true beim Drücken (entprellt)
  bool pressed() {
    bool r = digitalRead(pin);
    if (r != lastRead) {
      lastRead = r;
      changedMs = millis();
    }
    if (millis() - changedMs > 30 && r != stable) {
      stable = r;
      return stable == LOW;
    }
    return false;
  }
};
Button btnStart(PIN_BTN_START), btnMode(PIN_BTN_MODE);

void onStart() {
  if (demoActive()) {
    stopDemo("gestoppt (START-Taster)");
    return;
  }
  if (state != IDLE) {
    stopRun("START-Taster");
    return;
  }
  switch (mode) {
    case MODE_MAZE:
      startRun();
      break;
    case MODE_DEMO:
      startDemo();
      break;
    case MODE_SENSORS:
      sensorLive = !sensorLive;
      Con.println(sensorLive ? F("Sensortest EIN") : F("Sensortest AUS"));
      break;
    case MODE_CALIBRATE:
      calibrate();
      break;
    default:
      break;
  }
}

void onMode() {
  if (state != IDLE || demoActive()) return;
  mode = (Mode)((mode + 1) % MODE_COUNT);
  sensorLive = (mode == MODE_SENSORS);
  ledMode();
  Con.printf("Modus: %s\n", MODE_NAMES[mode]);
  if (mode == MODE_CALIBRATE) {
    calStep = 0;
    calibrateHint();
  }
}

// ============================ Serial Monitor ============================
void printHelp() {
  Con.println();
  Con.println(F("=== Maze-Roboter ==="));
  Con.println(F("  M          naechster Modus (wie Taster MODUS)"));
  Con.println(F("  S          Start / Stopp (wie Taster START)"));
  Con.println(F("  V          Abstaende live anzeigen (ein/aus)"));
  Con.println(F("  I [maske]  Sensoren neu suchen (Maske: 1 links, 2 vorne, 4 rechts, z.B. I 3)"));
  Con.println(F("  C          Kalibrieren, naechster Schritt (1 Rad links an Wand, 2 Rad rechts, 3 Mitte)"));
  Con.println(F("  G <mm>     geradeaus fahren, mit Wandregelung (z.B. G 540)"));
  Con.println(F("  D <grad>   auf der Stelle drehen, + = links (z.B. D 90)"));
  Con.println(F("  P          Demo: vorwaerts, rueckwaerts, links/rechts drehen"));
  Con.println(F("  T          Regeldaten der Fahrten anzeigen (ein/aus)"));
  Con.println(F("  W          WLAN starten (am PC-USB aus: nur mit Akku/Netzteil/aktivem Hub)"));
  Con.println(F("  H          diese Hilfe"));
  Con.printf("  Modus: %s | Mitte L %.0f / R %.0f mm, Frontwand %.0f mm | Motorspannung %.1f V\n",
                MODE_NAMES[mode], centerLeft, centerRight, frontStop, SUPPLY_V);
  Con.println();
}

bool manualMove = false;  // G/D-Befehl läuft

void handleSerial() {
  if (!Con.available()) return;
  String line = Con.readStringUntil('\n');
  line.trim();

  if (demoActive()) {
    stopDemo("gestoppt (Eingabe)");
    return;
  }
  if (state != IDLE) {
    stopRun("Eingabe im Serial Monitor");
    return;
  }
  if (manualMove && drive::busy()) {
    drive::abort("Eingabe im Serial Monitor");
    drive::disable();
    manualMove = false;
    return;
  }
  if (line.length() == 0) return;

  char c = toupper(line.charAt(0));
  float value = line.substring(1).toFloat();
  switch (c) {
    case 'M': onMode(); break;
    case 'S': onStart(); break;
    case 'C': calibrate(); break;
    case 'H': case '?': printHelp(); break;
    case 'I':
      sensorLive = false;
      Con.println(F("Sensoren werden neu gesucht ..."));
      if (tof::begin(value > 0 ? (uint8_t)value : 7)) {
        ledMode();
      } else {
        led(60, 0, 0);
      }
      break;
    case 'P':
      startDemo();
      break;
    case 'T':
      drive::setTelemetry(!drive::telemetryOn());
      Con.println(drive::telemetryOn() ? F("Regeldaten EIN (jede Fahrt alle 20 ms)") : F("Regeldaten AUS"));
      break;
    case 'W':
      net::start();
      break;
    case 'X':
      sensorLive = false;
      tof::xshutTest();
      led(60, 0, 0);
      break;
    case 'V':
      sensorLive = !sensorLive;
      Con.println(sensorLive ? F("Abstaende live EIN") : F("Abstaende live AUS"));
      break;
    case 'G':
      drive::enable();
      wallSteerReset();
      psi = 0;                   // aktuelle Richtung = geradeaus (Bezug für die Lenkung)
      phiOffset = encoderPhi();
      manualMove = drive::straight(value, EXPLORE_SPEED, true);
      break;
    case 'D':
      drive::enable();
      manualMove = drive::turn(value, TURN_SPEED);
      break;
    default:
      Con.println(F("Unbekannter Befehl, H = Hilfe"));
  }
}

// ============================ Setup und Loop ============================
void setup() {
  // Zuerst alle Abstandssensoren aus: Nach einem Neustart ohne Stromunterbrechung würden sie sonst
  // weitermessen und schon während des Starts Strom ziehen.
  for (int pin : {PIN_XSHUT_LEFT, PIN_XSHUT_FRONT, PIN_XSHUT_RIGHT}) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Con.begin(115200);
  Con.setTimeout(20);
  delay(500);
  Con.println(F("\n*** Maze-Roboter startet"));

  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  drive::begin();
  loadCalibration();

  // Am PC-USB reicht der Strom nicht sicher für drei messende Sensoren. Startet man sie dort
  // automatisch, endet ein Brownout in einer Neustart-Schleife. Deshalb dort erst mit Befehl I.
  bool sensorsOk = false;
  if (net::lowPower()) {
    Con.println(F("Am PC-USB: Sensoren nicht automatisch gestartet -> mit I starten (I 3 = links+vorne)"));
  } else {
    sensorsOk = tof::begin();
  }
  net::begin();  // nach den Sensoren: WLAN-Stromspitzen erst, wenn alles initialisiert ist
  printHelp();
  if (sensorsOk) {
    ledMode();
  } else {
    led(60, 0, 0);
    Con.println(F("Nicht alle Sensoren gefunden -> LED rot. Sensortest (MODUS) zeigt, welche laufen."));
  }
}

void loop() {
  tof::update();
  net::update();
  handleSerial();
  if (btnStart.pressed()) onStart();
  if (btnMode.pressed()) onMode();

  static uint32_t lastControl = 0;
  uint32_t now = millis();
  if (now - lastControl >= CONTROL_MS) {
    float dt = (now - lastControl) / 1000.0f;
    lastControl = now;
    float steer = wallSteerUpdate();
    drive::update(dt, steer);
    runUpdate();
    demoUpdate();
    if (manualMove && !drive::busy()) {
      manualMove = false;
      drive::disable();
      Con.printf("Fahrt %s\n", drive::lastOk() ? "fertig" : "abgebrochen");
    }
  }

  static uint32_t lastPrint = 0;
  if (sensorLive && state == IDLE && now - lastPrint >= 200) {
    lastPrint = now;
    printSensors();
  }
}
