#pragma once
// Alle Einstellungen des Maze-Roboters an einer Stelle.
#include <Arduino.h>

// ============================ Pins (ESP32-S3 DevKitC-1) ============================
// Motoren wie im Projekt "Motoren_ansteuern" getestet:
// linker Motor an TB6612 Kanal B (GPIO 7/15/16), rechter Motor an Kanal A (GPIO 4/5/6)
constexpr int PIN_L_PWM = 7;
constexpr int PIN_L_IN1 = 15;
constexpr int PIN_L_IN2 = 16;
constexpr int PIN_R_PWM = 4;
constexpr int PIN_R_IN1 = 5;
constexpr int PIN_R_IN2 = 6;
constexpr int PIN_STBY  = 17;   // HIGH = Treiber aktiv

constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 8;
constexpr int PIN_ENC_R_A = 9;
constexpr int PIN_ENC_R_B = 10;

constexpr int PIN_BTN_START = 1;   // Taster gegen GND
constexpr int PIN_BTN_MODE  = 2;   // Taster gegen GND

// I2C der drei VL53L0X. Welcher der beiden Pins SDA ist, erkennt das Programm beim Start selbst.
constexpr int PIN_I2C_1 = 41;
constexpr int PIN_I2C_2 = 42;
constexpr int PIN_XSHUT_LEFT  = 14;   // getauscht: Sensor an GPIO 14 sitzt links
constexpr int PIN_XSHUT_FRONT = 11;
constexpr int PIN_XSHUT_RIGHT = 13;   // getauscht: Sensor an GPIO 13 sitzt rechts

// RGB-LED auf dem Board (YD-ESP32-S3: 48, Espressif DevKitC-1 v1.1: 38)
constexpr int PIN_STATUS_LED = 48;

// ============================ WLAN (Zugangsdaten in secrets.h) ============================
// WLAN braucht kurzzeitig viel Strom. Am schwachen PC-USB kann das einen Brownout auslösen,
// dann hier false setzen oder über Akku / USB-Netzteil versorgen.
constexpr bool WIFI_ENABLED = false;   // aus: Arbeit über USB (für WLAN braucht der ESP einen 5-V-Wandler vom Akku)
constexpr const char *WIFI_HOSTNAME = "maze-roboter";   // erreichbar als maze-roboter.local
constexpr const char *AP_SSID = "Maze-Roboter";         // eigener Hotspot, falls kein WLAN
constexpr const char *AP_PASSWORD = "maze-roboter";     // mindestens 8 Zeichen
// Sendeleistung gedrosselt: weniger Stromspitzen, reicht im Raum völlig
#define WIFI_TX_POWER WIFI_POWER_8_5dBm

// Nur bei schwacher Versorgung über den PC-USB (ohne Akku/Kondensator) auf true setzen: Dann starten
// die Sensoren am PC erst mit Befehl I und messen nur alle 60 ms. Mit Akku + Kondensator: false.
constexpr bool LOW_POWER_ON_PC_USB = true;   // ESP hängt am PC-USB (Akku versorgt nur die Motoren)

// ============================ Motoren und Versorgung ============================
constexpr bool INVERT_LEFT  = true;    // Drehrichtung umkehren, falls ein Rad falsch herum dreht
constexpr bool INVERT_RIGHT = true;
constexpr uint32_t PWM_FREQ = 20000;   // 20 kHz, unhörbar
constexpr uint8_t  PWM_RES  = 10;      // Hardware-PWM 0 ... 1023 (im Programm weiter 0 ... 255, nur feiner gestuft)

// Die Reglerwerte unten wurden mit 5 V Motorspannung eingestellt (USB-Modul HW-373).
// Hier die tatsächliche Motorspannung eintragen: 5.0 = Akku mit 5-V-Wandler / USB-Modul, 7.4 = 2S-LiPo direkt.
// Alle PWM-Werte werden damit automatisch umgerechnet.
constexpr float SUPPLY_V    = 7.0f;    // aktuell: ca. 7 V an VM (2S-Akku)
constexpr float TUNED_AT_V  = 5.0f;
constexpr float MOTOR_V_MAX = 6.0f;    // 6-V-Motoren: höhere Spannung per PWM begrenzen

// ============================ Fahrzeug ============================
constexpr float WHEEL_DIAMETER_MM = 31.5f;   // gemessen
// Radmitte zu Radmitte, gemessen 86 mm. Dreht der Roboter zu weit -> größer, zu wenig -> kleiner.
constexpr float TRACK_WIDTH_MM = 86.0f;
// 7 Pulse pro Motorumdrehung x 4 Flanken x Getriebe 10 = 280 Zählschritte pro Radumdrehung
constexpr float COUNTS_PER_WHEEL_REV = 280.0f;
constexpr float MM_PER_COUNT = PI * WHEEL_DIAMETER_MM / COUNTS_PER_WHEEL_REV;

// ============================ Radregler (PWM-Werte bei TUNED_AT_V) ============================
constexpr uint32_t CONTROL_MS     = 20;      // Regeltakt 50 Hz
constexpr float ACCEL_MM_S2       = 400.0f;  // maximale Beschleunigung beim Anfahren und Bremsen
constexpr float JERK_MM_S3        = 1600.0f; // so schnell baut sich die Beschleunigung auf (0 -> max in 0,25 s)
// Glättung des Fahrplans (gleitender Mittelwert über so viele Regeltakte, 12 x 20 ms = 0,24 s):
// Anfahren und vor allem Bremsen setzen weich ein, der Roboter nickt/wippt nicht. 1 = aus (wie früher).
// Größer = weicher, aber jede Fahrt dauert um diese Zeit länger.
constexpr int SMOOTH_STEPS        = 12;
constexpr float V_START_MM_S      = 40.0f;   // Startgeschwindigkeit: langsamer läuft ein N20 nicht gleichmäßig
// Vorsteuerung auf dem Boden gemessen (7 V): ca. PWM 30 beim Anfahren, ca. 65 bei 180 mm/s.
// Die Werte hier gelten bei 5 V (TUNED_AT_V) und werden automatisch auf SUPPLY_V umgerechnet.
constexpr float KFF               = 0.37f;   // Vorsteuerung: PWM pro mm/s
constexpr float FF_OFFSET         = 25.0f;   // Vorsteuerung: Grundanteil (Haft- und Rollreibung)
constexpr float PWM_OFFSET        = 14.0f;   // Mindest-PWM während der Fahrt (Werte bei 5 V, wird auf SUPPLY_V umgerechnet)
constexpr float KP                = 2.5f;    // PWM pro mm Rückstand
constexpr float KI                = 3.0f;    // PWM pro mm*s Rückstand (klein: sonst pendeln die Räder vor/zurück)
constexpr float I_LIMIT_PWM       = 50.0f;
constexpr float KSYNC             = 1.5f;    // Gleichlauf: PWM pro mm Unterschied zwischen den Rädern
constexpr float SETTLE_PWM        = 55.0f;   // PWM fürs Ankriechen der letzten Millimeter (muss Haftreibung überwinden)
constexpr float MAX_FOLLOW_ERR_MM = 40.0f;   // größerer Rückstand -> Abbruch (Rad blockiert?)
constexpr float DONE_TOL_MM       = 2.0f;
constexpr uint32_t SETTLE_MS      = 500;
constexpr float AHEAD_RELEASE_MM  = 4.0f;

// ============================ Labyrinth ============================
// Kartierung: true = merkt sich besuchte Zellen (fährt nach Sackgassen gezielt zurück, keine Schleifen).
// false = reagiert nur auf das, was er sieht: rechts offen -> rechts, sonst links, sonst geradeaus,
// sonst umdrehen. Läuft, bis er gestoppt wird.
constexpr bool USE_MAP = false;
constexpr int SENSE_SAMPLES = 5;           // Messungen je Sensor in der Zellmitte (Mehrheit entscheidet)
// Labyrinth: Gang 150 mm breit, Feld 103 x 103 cm -> 6 x 6 Zellen, Wände ca. 18,5 mm dick
// Zellraster = Gang + Wand = (1030 - 18,5) / 6 = 168,5 mm
constexpr float CELL_MM        = 168.5f;   // Zellraster (Mitte zu Mitte)
constexpr float EXPLORE_SPEED  = 140.0f;   // mm/s geradeaus
constexpr float TURN_SPEED     = 70.0f;    // mm/s der Räder beim Drehen auf der Stelle
constexpr float ALIGN_SPEED    = 60.0f;    // mm/s beim Ausrichten an der Frontwand

// Wand erkannt, wenn der Sensor näher als dieser Abstand misst (in Zellmitte)
constexpr int SIDE_WALL_MM  = 120;
constexpr int FRONT_WALL_MM = 140;

// Abstände in Zellmitte. Startwerte – mit dem Modus "Kalibrieren" messen, sie werden gespeichert.
constexpr float DEFAULT_CENTER_LEFT_MM  = 50.0f;
constexpr float DEFAULT_CENTER_RIGHT_MM = 50.0f;
constexpr float DEFAULT_FRONT_STOP_MM   = 45.0f;

// Wandregler: Aus dem seitlichen Versatz e wird ein kleiner Wunschwinkel zur Gangmitte berechnet,
// auf den sanft geregelt wird. Den tatsächlichen Winkel liefert die Abstandsänderung pro mm Fahrt.
constexpr float WALL_KE         = 0.006f;  // Wunschwinkel in rad pro mm Versatz (10 mm -> ca. 3,4 Grad)
constexpr float WALL_KTHETA     = 4.0f;    // 1/s: wie schnell der Winkel nachgeführt wird
constexpr float WALL_THETA_MAX  = 6.0f;    // Grad: maximaler Wunschwinkel im normalen Betrieb
constexpr float W_MAX = 1.2f;              // maximale Lenkung in rad/s
// Mindestabstand Rad -> Wand. Wie weit der Sensor misst, wenn das Rad an der Wand steht, lernt
// der Roboter beim Kalibrieren (Schritt 1 und 2). Startwert, falls noch nicht kalibriert: 10 mm.
constexpr float WALL_CLEARANCE_MM        = 20.0f;
constexpr float DEFAULT_WHEEL_AT_WALL_MM = 10.0f;
constexpr float WALL_THETA_CLOSE   = 12.0f;  // Grad: maximaler Wunschwinkel, wenn das Rad zu nah an der Wand ist

// Winkelkorrektur: Aus dem Verlauf des Seitenabstands beim Geradeausfahren wird der Winkel zur
// Wand bestimmt. In der nächsten Zellmitte dreht sich der Roboter um diesen Fehler gerade.
constexpr float FIT_WINDOW_MM   = 90.0f;  // letzte so viele mm der Fahrt auswerten
constexpr float FIT_MIN_SPAN_MM = 40.0f;  // mindestens so lange Wand am Stück gesehen
constexpr float ANGLE_FIX_DEG   = 2.0f;   // kleinere Winkelfehler nicht korrigieren
constexpr float ANGLE_MAX_DEG   = 15.0f;  // größere Messwerte als Fehlmessung verwerfen
constexpr uint32_t TOF_MAX_AGE_MS = 80;   // ältere Messwerte nicht zum Lenken verwenden
constexpr int FRONT_USE_MM = 260;         // Frontwand näher als das -> Fahrstrecke daran anpassen
constexpr float ALIGN_TOL_MM = 8.0f;      // so genau wird an der Frontwand nachgerückt

constexpr uint32_t START_DELAY_MS = 2000;  // Zeit, um nach dem Startknopf die Hand wegzunehmen
// Startversatz: So weit fährt er nach dem Countdown vor, bevor er die erste Entscheidung trifft.
// Er soll mit der Radachse in der Zellmitte stehen. Biegt er zu früh ab -> größer, zu spät -> kleiner.
constexpr float START_OFFSET_MM = 60.0f;
