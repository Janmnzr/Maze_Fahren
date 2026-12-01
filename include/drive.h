#pragma once
// Motoren, Encoder und geregelte Fahrten (Fahrplan mit Rampen + PI-Regler je Rad).
#include <Arduino.h>

namespace drive {

void begin();
void enable();                 // Treiber einschalten
void disable();                // Treiber in Standby
void brake();                  // beide Motoren aktiv bremsen
void counts(long &left, long &right);

// Geregelte Fahrten. Gibt false zurück, wenn die Motoren aus sind oder die Werte ungültig.
bool straight(float mm, float speed, bool wallSteer);  // mm < 0 = rückwärts
bool turn(float deg, float speed);                     // deg > 0 = links herum
bool busy();                   // Fahrt läuft
bool lastOk();                 // letzte Fahrt ohne Abbruch beendet
void setTelemetry(bool on);    // Regeldaten jeder Fahrt ausgeben (Befehl T)
bool telemetryOn();
void abort(const char *reason);

// Im Regeltakt aufrufen. steerRadS = Lenkwunsch in rad/s (> 0 = nach links), nur bei
// Geradeausfahrten mit wallSteer = true wirksam.
void update(float dt, float steerRadS);

float remaining();             // geplanter Reststrecke in mm
float speed();                 // aktuelle Plan-Geschwindigkeit in mm/s
void shortenTo(float remainingMm);  // Geradeausfahrt früher beenden (Frontwand)

}  // namespace drive
