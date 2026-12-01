# Maze_Fahren – erste Labyrinthfahrt

Der Roboter fährt Zelle für Zelle durch das Labyrinth und folgt dabei einer Wand (rechte oder linke Hand). Auf den Geraden hält er sich über die seitlichen Sensoren mittig im Gang. Vor einer Frontwand richtet er seinen Abstand aus, damit sich Encoderfehler nicht aufsummieren.

Ein Ziel kennt er noch nicht (der Farbsensor fehlt noch). Er fährt, bis du START drückst.

## Dateien

| Datei | Inhalt |
|---|---|
| `include/config.h` | **Alle Einstellungen**: Pins, Motorspannung, Geschwindigkeiten, Wand-Schwellen, Reglerwerte |
| `src/main.cpp` | Taster, Betriebsarten, Wandregler, Labyrinthfahrt |
| `src/drive.cpp` | Motoren, Encoder, geregelte Fahrten (übernommen aus `Motoren_ansteuern`) |
| `src/tof.cpp` | Die drei VL53L0X mit Adressvergabe über XSHUT |

## Vor dem ersten Hochladen

In `include/config.h` prüfen:

- **`SUPPLY_V`**: Motorspannung. `7.4` für den 2S-LiPo, `5.0`, wenn die Motoren noch am USB-Modul HW-373 hängen. Die Reglerwerte aus `Motoren_ansteuern` (eingestellt mit 5 V) werden damit automatisch umgerechnet, und die Motoren bekommen höchstens 6 V.
- **XSHUT-Pins**: links 13, vorne 11, rechts 14. Falls du anders verdrahtet hast, hier ändern.
- SDA und SCL (GPIO 41/42) erkennt das Programm selbst, die Reihenfolge ist egal.

## Hochladen

1. Ordner `Maze_Fahren` in VS Code öffnen (*Datei → Ordner öffnen*).
2. USB-Kabel an die Buchse **„USB“** des ESP32.
3. Unten in der Statusleiste auf **→ (Upload)** klicken.
4. Danach auf das **Stecker-Symbol (Serial Monitor)** klicken. `H` + Enter zeigt die Hilfe.

## Bedienung

| Taster | Wirkung |
|---|---|
| **MODUS** (GPIO 2) | wechselt die Betriebsart (nur im Stand) |
| **START** (GPIO 1) | startet die Betriebsart; während der Fahrt: **Stopp** |

| LED | Betriebsart | START bewirkt |
|---|---|---|
| grün | Labyrinth, rechte Hand | Fahrt startet nach 2 s (LED blinkt weiß) |
| blau | Labyrinth, linke Hand | wie oben |
| gelb | Sensortest | Abstände live im Serial Monitor ein/aus |
| lila | Kalibrieren | misst die Abstände in Zellmitte und speichert sie |
| **rot** | Fehler | z. B. ein Sensor fehlt, Details im Serial Monitor |

Im Serial Monitor gibt es dieselben Funktionen als Befehle (`M`, `S`, `V`, `C`) und zusätzlich `G 540` (540 mm geradeaus mit Wandregelung) und `D 90` (90° links drehen). Jede Eingabe während einer Fahrt stoppt den Roboter.

## Inbetriebnahme Schritt für Schritt

**1. Sensoren prüfen (Roboter in der Hand, Motoren egal)**
- Nach dem Start muss im Serial Monitor bei allen drei Sensoren „OK“ stehen.
- MODUS bis gelb, dann START. Jetzt laufen die Abstände durch.
- Mit der Hand nacheinander jeden Sensor abdecken: **links muss sich „L“ ändern, vorne „V“, rechts „R“.** Ändert sich der falsche Wert, sind XSHUT-Kabel vertauscht. Dann die Pins in `config.h` tauschen.

**2. Kalibrieren (einmalig, wird gespeichert)**
- Roboter **genau mittig** in eine Zelle mit Wänden links, vorne und rechts stellen, gerade ausgerichtet.
- MODUS bis lila, dann START.
- Die gemessenen Abstände werden gespeichert und bleiben auch nach dem Ausschalten erhalten.

**3. Geradeausfahrt mit Wandregelung testen**
- Roboter in einen langen geraden Gang stellen, im Serial Monitor `G 540` (drei Zellen).
- Er sollte mittig bleiben und nicht pendeln.

**4. Drehungen testen**
- `D 90`, `D -90`, `D 180`. Dreht er zu weit, `TRACK_WIDTH_MM` in `config.h` größer machen, bei zu wenig kleiner.

**5. Labyrinth**
- Roboter mittig in die Startzelle stellen, Blick in den offenen Gang.
- MODUS bis grün (oder blau), START, Hand weg.
- Im Serial Monitor siehst du für jede Zelle die Abstände, die erkannten Wände und die Entscheidung, z. B.
  `Zelle (0,2) N | L   48  V  233  R  140 mm | Waende L-- | -> rechts`

## Wenn etwas nicht passt

| Problem | Ursache / Abhilfe |
|---|---|
| Sensor „FEHLT“ | XSHUT-Kabel prüfen, 3V3/GND am Modul, Lötstellen |
| Kein Sensor antwortet | SDA/SCL vertauscht ist egal; prüfen, ob beide an GPIO 41/42 hängen und Strom haben |
| Roboter pendelt im Gang | `KW` kleiner (z. B. 0.02) oder `KWD` größer (z. B. 0.006) |
| Roboter driftet trotzdem an eine Wand | `KW` größer; Kalibrierung wiederholen |
| Wände werden nicht erkannt / Phantomwände | `SIDE_WALL_MM` bzw. `FRONT_WALL_MM` anpassen (im Sensortest die Werte mit und ohne Wand ablesen; die Schwelle liegt dazwischen) |
| Hält vor der Frontwand zu nah / zu weit | Kalibrierung wiederholen (Wert `Frontwand`) |
| „Rad haengt hinterher“ | Akku leer, Rad blockiert oder `SUPPLY_V` falsch eingestellt |
| Drehungen zu weit / zu kurz | `TRACK_WIDTH_MM` anpassen |
| LED leuchtet gar nicht | Board hat die RGB-LED an GPIO 38: `PIN_STATUS_LED` in `config.h` ändern |

## Nächste Schritte

- Karte speichern und Floodfill statt Wandfolger (findet garantiert jedes Ziel)
- Farbsensor für Start- und Zielfeld
- MPU6050 für genaue Drehungen
- Akkumessung für die 6-V-Begrenzung
- Fahren ohne Halt in jeder Zelle und Kurven ohne Stillstand
