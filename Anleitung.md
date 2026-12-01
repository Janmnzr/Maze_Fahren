# Anleitung – Maze_Fahren

Der Roboter fährt Zelle für Zelle durch das Labyrinth. In jeder Zellmitte misst er die Wände links, vorne und rechts und entscheidet, wohin es weitergeht. Auf den Geraden hält er sich über die seitlichen Sensoren mittig im Gang. Vor einer Frontwand richtet er seinen Abstand aus, damit sich Encoderfehler nicht aufsummieren.

Zwei Fahrweisen (Einstellung `USE_MAP` in `include/config.h`):

- **`false` (aktuell)**: Wandfolger. Er reagiert nur auf das, was er sieht, und fährt, bis er gestoppt wird.
- **`true`**: Kartierung (Tiefensuche). Er merkt sich besuchte Zellen, fährt nach Sackgassen gezielt zur letzten Abzweigung zurück und hält an, wenn alles Erreichbare erkundet ist.

Ein Ziel kennt er noch nicht (der Farbsensor fehlt noch).

---

## 1. Einrichten

### Software

1. [VS Code](https://code.visualstudio.com/) installieren.
2. In VS Code die Erweiterung **PlatformIO IDE** installieren.
3. Projekt holen:
   ```bash
   git clone https://github.com/Janmnzr/Maze_Fahren.git
   ```
4. Ordner `Maze_Fahren` in VS Code öffnen (*Datei → Ordner öffnen*). PlatformIO lädt beim ersten Mal die ESP32-Plattform und die VL53L0X-Bibliothek, das dauert ein paar Minuten.

### Zugangsdaten anlegen

Die Datei `include/secrets.h` ist **nicht** auf GitHub (sie enthält Passwörter). Ohne sie lässt sich das Projekt nicht bauen:

1. `include/secrets.example.h` kopieren und die Kopie `include/secrets.h` nennen.
2. Eintragen:
   - `WIFI_SSID` / `WIFI_PASSWORD`: dein WLAN (nur 2,4 GHz). Leer lassen = der Roboter macht einen eigenen Hotspot.
   - `OTA_PASSWORD`: muss mit `--auth=...` in `platformio.ini` übereinstimmen.

Wer kein WLAN braucht, lässt alle Werte leer.

### Einstellungen prüfen (`include/config.h`)

| Wert | Bedeutung |
|---|---|
| `SUPPLY_V` | Tatsächliche Motorspannung. `7.0`–`7.4` für den 2S-LiPo direkt, `5.0` mit 5-V-Wandler/USB-Modul. Alle PWM-Werte werden damit umgerechnet, die Motoren bekommen höchstens 6 V. |
| `PIN_XSHUT_LEFT/FRONT/RIGHT` | Welcher XSHUT-Pin zu welchem Sensor gehört (aktuell links 14, vorne 11, rechts 13). |
| `PIN_STATUS_LED` | 48 für YD-ESP32-S3, 38 für Espressif DevKitC-1 v1.1. |
| `WIFI_ENABLED` | `true` = WLAN beim Start einschalten. Am PC-USB besser `false` (Brownout-Gefahr). |
| `LOW_POWER_ON_PC_USB` | `true`, wenn der ESP nur am PC-USB hängt: Sensoren starten dann erst mit Befehl `I` und messen langsamer. Mit Akku + Kondensator: `false`. |
| `USE_MAP` | Wandfolger (`false`) oder Kartierung (`true`), siehe oben. |

SDA und SCL (GPIO 41/42) erkennt das Programm selbst, die Reihenfolge ist egal.

---

## 2. Hochladen

### Über USB

1. USB-Kabel an die Buchse **„USB“** des ESP32 (nicht „COM/UART“).
2. Unten in der Statusleiste muss die Umgebung **`env:esp32s3`** gewählt sein.
3. Auf **→ (Upload)** klicken.
4. Danach auf das **Stecker-Symbol (Serial Monitor)** klicken. `H` + Enter zeigt die Hilfe.

### Über WLAN (optional)

Das erste Mal muss immer per USB geflasht werden.

1. WLAN am Roboter einschalten: `WIFI_ENABLED = true` oder im Serial Monitor `W` eingeben. Der ESP braucht dafür eine kräftige Versorgung (Akku mit 5-V-Wandler, USB-Netzteil oder aktiver Hub).
2. PC und Roboter müssen im selben WLAN sein.
3. In der Statusleiste die Umgebung **`env:esp32s3_wlan`** wählen, dann wie gewohnt Upload bzw. Serial Monitor (läuft per Telnet über Port 23).
4. Hängt der Roboter im eigenen Hotspot `Maze-Roboter`: in `platformio.ini` `maze-roboter.local` durch `192.168.4.1` ersetzen.
5. Windows-Firewall: beim ersten Upload Python den Zugriff erlauben, sonst bleibt OTA hängen.

---

## 3. Bedienung

### Taster

| Taster | Wirkung |
|---|---|
| **MODUS** (GPIO 2) | wechselt die Betriebsart (nur im Stand) |
| **START** (GPIO 1) | startet die Betriebsart; während der Fahrt: **Stopp** |

### Betriebsarten (Farbe der LED)

| LED | Betriebsart | START bewirkt |
|---|---|---|
| grün | Labyrinth erkunden | Fahrt startet nach 2 s (LED blinkt), Hand wegnehmen |
| türkis | Demo-Fahrt | vorwärts, rückwärts, links drehen, zurück, rechts drehen, zurück (ohne Sensoren) |
| gelb | Sensortest | Abstände live im Serial Monitor ein/aus |
| lila | Kalibrieren | misst den aktuellen Kalibrierschritt (siehe unten) |
| **rot** | Fehler | z. B. Sensor fehlt, Details im Serial Monitor |

### Befehle im Serial Monitor (115200 Baud)

| Befehl | Wirkung |
|---|---|
| `H` | Hilfe und aktuelle Kalibrierwerte |
| `M` | nächste Betriebsart (wie MODUS) |
| `S` | Start / Stopp (wie START) |
| `V` | Abstände live anzeigen ein/aus |
| `I [maske]` | Sensoren neu suchen; Maske 1 = links, 2 = vorne, 4 = rechts (z. B. `I 3`) |
| `C` | nächster Kalibrierschritt |
| `G <mm>` | geradeaus fahren mit Wandregelung, z. B. `G 540` |
| `D <grad>` | auf der Stelle drehen, + = links, z. B. `D 90` |
| `P` | Demo-Fahrt |
| `T` | Regeldaten jeder Fahrt anzeigen ein/aus (alle 20 ms) |
| `W` | WLAN starten |
| `X` | XSHUT-Test der Sensoren |

**Jede Eingabe während einer Fahrt stoppt den Roboter.**

---

## 4. Inbetriebnahme Schritt für Schritt

**Schritt 1 – Sensoren prüfen** (Roboter in der Hand, Motoren egal)
- Nach dem Start muss im Serial Monitor bei allen drei Sensoren „OK“ stehen. Bei `LOW_POWER_ON_PC_USB = true` zuerst `I` eingeben.
- MODUS bis **gelb**, dann START. Jetzt laufen die Abstände durch.
- Nacheinander jeden Sensor mit der Hand abdecken: **links muss sich „L“ ändern, vorne „V“, rechts „R“.** Ändert sich der falsche Wert, sind XSHUT-Kabel vertauscht: Pins in `config.h` tauschen.

**Schritt 2 – Demo-Fahrt** (Motoren und Drehrichtung prüfen)
- Roboter auf den Boden, MODUS bis **türkis**, START.
- Dreht ein Rad falsch herum: `INVERT_LEFT` bzw. `INVERT_RIGHT` in `config.h` umstellen.

**Schritt 3 – Kalibrieren** (einmalig, wird gespeichert)
- MODUS bis **lila**. Für jeden Schritt den Roboter hinstellen und START (oder `C`) drücken:
  1. Roboter gerade mit dem **linken Rad an die linke Wand** stellen.
  2. Roboter gerade mit dem **rechten Rad an die rechte Wand** stellen.
  3. **Radachse genau in die Zellmitte** einer Zelle mit Wänden links, vorne und rechts, gerade ausgerichtet.
- Nach Schritt 3 werden alle Werte gespeichert und bleiben auch nach dem Ausschalten erhalten. Erscheint eine „Achtung“-Meldung, die Werte und Schwellen prüfen.

**Schritt 4 – Geradeausfahrt mit Wandregelung**
- Roboter in einen langen geraden Gang stellen, im Serial Monitor `G 540` (drei Zellen).
- Er sollte mittig bleiben und nicht pendeln.

**Schritt 5 – Drehungen**
- `D 90`, `D -90`, `D 180`. Dreht er zu weit: `TRACK_WIDTH_MM` größer, zu wenig: kleiner.

**Schritt 6 – Labyrinth**
- Roboter in die Startzelle stellen, Blick in den offenen Gang.
- MODUS bis **grün**, START, Hand weg.
- Im Serial Monitor erscheint für jede Zelle eine Zeile mit Abständen, erkannten Wänden und Entscheidung, z. B.
  `Zelle (0,2) N | L   48  V  233  R  140 mm | Waende L-- | -> rechts`
- Biegt er in der ersten Zelle zu früh ab: `START_OFFSET_MM` größer, zu spät: kleiner.

---

## 5. Fehlersuche

| Problem | Ursache / Abhilfe |
|---|---|
| Build-Fehler `secrets.h: No such file` | `include/secrets.example.h` nach `include/secrets.h` kopieren (siehe Abschnitt 1) |
| Sensor „FEHLT“ | XSHUT-Kabel prüfen, 3V3/GND am Modul, Lötstellen; danach `I` |
| Kein Sensor antwortet | Hängen SDA/SCL an GPIO 41/42 und haben die Module Strom? |
| ESP startet ständig neu (Brownout) | WLAN aus (`WIFI_ENABLED = false`), `LOW_POWER_ON_PC_USB = true` oder kräftigere Versorgung |
| Roboter pendelt im Gang | `WALL_KE` kleiner oder `WALL_KTHETA` kleiner |
| Roboter driftet an eine Wand | `WALL_KE` größer; Kalibrierung wiederholen |
| Wände werden nicht erkannt / Phantomwände | `SIDE_WALL_MM` bzw. `FRONT_WALL_MM` anpassen: im Sensortest die Werte mit und ohne Wand ablesen, die Schwelle liegt dazwischen |
| Hält vor der Frontwand zu nah / zu weit | Kalibrierung (Schritt 3) wiederholen |
| „Rad haengt hinterher“ / Fahrt bricht ab | Akku leer, Rad blockiert oder `SUPPLY_V` falsch |
| Drehungen zu weit / zu kurz | `TRACK_WIDTH_MM` anpassen |
| Zellen zu kurz / zu lang | `CELL_MM` bzw. `WHEEL_DIAMETER_MM` prüfen |
| LED leuchtet gar nicht | `PIN_STATUS_LED` in `config.h` auf 38 oder 48 ändern |
| OTA-Upload hängt | Firewall: Python erlauben; gleiches WLAN? `OTA_PASSWORD` = `--auth` in `platformio.ini`? |

---

## 6. Auf GitHub hochladen

```bash
git add .
git commit -m "Beschreibung der Änderung"
git push
```

`.gitignore` sorgt dafür, dass Build-Ordner (`.pio/`), rechnerspezifische VS-Code-Dateien und **`include/secrets.h`** nicht hochgeladen werden. Vor jedem `git push` kurz mit `git status` prüfen, dass keine Passwörter dabei sind.
