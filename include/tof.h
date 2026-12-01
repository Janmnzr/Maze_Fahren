#pragma once
// Drei Abstandssensoren VL53L0X an einem I2C-Bus. Beim Start bekommt jeder Sensor über seinen
// XSHUT-Pin nacheinander eine eigene Adresse (ab Werk haben alle 0x29).
#include <Arduino.h>

namespace tof {

enum Id { LEFT = 0, FRONT = 1, RIGHT = 2, COUNT = 3 };

bool begin(uint8_t mask = 7);  // true, wenn alle laufen. mask: 1 = links, 2 = vorne, 4 = rechts
void update();                // nicht blockierend, so oft wie möglich aufrufen
bool ok(int id);              // Sensor gefunden und initialisiert
int mm(int id);               // letzter Messwert in mm, -1 = nichts in Reichweite / ungültig
bool fresh(int id, uint32_t maxAgeMs);  // Messung jünger als maxAgeMs
uint32_t seq(int id);         // zählt jede neue Messung hoch
const char *name(int id);
void xshutTest();            // Verkabelungstest der XSHUT-Pins (Befehl X)

}  // namespace tof
