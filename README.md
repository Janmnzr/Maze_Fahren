# Maze_Fahren

Firmware für einen kleinen Labyrinth-Roboter auf Basis eines **ESP32-S3**. Der Roboter fährt Zelle für Zelle durch ein Labyrinth, erkennt die Wände mit drei Time-of-Flight-Sensoren und hält sich auf den Geraden mittig im Gang.

> Ausführliche Schritt-für-Schritt-Anleitung (Hochladen, Kalibrieren, Fehlersuche): **[Anleitung.md](Anleitung.md)**

## Funktionen

- **Labyrinthfahrt** als Wandfolger (rechte Hand) oder mit Karte (Tiefensuche, `USE_MAP` in `config.h`)
- **Wandregelung**: hält den Roboter über die seitlichen Sensoren in der Gangmitte, korrigiert Winkelfehler in der Zellmitte
- **Ausrichten an der Frontwand**, damit sich Encoderfehler nicht aufsummieren
- **Geregelte Fahrten** mit Encodern: Beschleunigungs- und Ruckbegrenzung, Gleichlauf beider Räder
- **Kalibrierung** in 3 Schritten, die Werte bleiben im Flash gespeichert
- **Bedienung** über zwei Taster + RGB-LED oder über den Serial Monitor
- **Optional WLAN**: Flashen über WLAN (OTA) und Serial Monitor per Telnet

## Hardware

| Bauteil | Funktion |
|---|---|
| ESP32-S3 DevKitC-1 N16R8 (16 MB Flash, 8 MB PSRAM) | Steuerung |
| TB6612FNG | Motortreiber |
| 2× GA12-N20 mit Encoder (Getriebe 1:10) | Antrieb, Räder Ø 31,5 mm, Spurweite 86 mm |
| 3× VL53L0X (links, vorne, rechts) | Abstandsmessung zu den Wänden |
| 2 Taster (START, MODUS) | Bedienung |
| 2S-LiPo (ca. 7,4 V) | Versorgung der Motoren |

Das Labyrinth: Feld 103 × 103 cm, 6 × 6 Zellen, Gangbreite 150 mm, Zellraster 168,5 mm.

### Pinbelegung

| Funktion | GPIO |
|---|---|
| Motor links (PWM / IN1 / IN2) | 7 / 15 / 16 |
| Motor rechts (PWM / IN1 / IN2) | 4 / 5 / 6 |
| TB6612 STBY | 17 |
| Encoder links (A / B) | 18 / 8 |
| Encoder rechts (A / B) | 9 / 10 |
| I²C (SDA/SCL, Reihenfolge wird automatisch erkannt) | 41 / 42 |
| XSHUT links / vorne / rechts | 14 / 11 / 13 |
| Taster START / MODUS (gegen GND) | 1 / 2 |
| RGB-LED auf dem Board | 48 (bei DevKitC-1 v1.1: 38) |

Alle Pins und Einstellungen stehen in [include/config.h](include/config.h).

## Schnellstart

Voraussetzung: [VS Code](https://code.visualstudio.com/) mit der Erweiterung **PlatformIO IDE**.

```bash
git clone https://github.com/Janmnzr/Maze_Fahren.git
cd Maze_Fahren
cp include/secrets.example.h include/secrets.h   # Windows: copy include\secrets.example.h include\secrets.h
```

1. Ordner in VS Code öffnen, PlatformIO lädt Plattform und Bibliotheken selbst.
2. In `include/config.h` die Motorspannung `SUPPLY_V` prüfen.
3. ESP32 über die Buchse **„USB“** anschließen, in der Statusleiste auf **→ Upload** klicken.
4. **Serial Monitor** öffnen (115200 Baud), `H` + Enter zeigt alle Befehle.

Kommandozeile statt VS Code:

```bash
pio run -t upload        # bauen und per USB hochladen
pio device monitor       # Serial Monitor
pio run -e esp32s3_wlan -t upload   # über WLAN hochladen (nach dem ersten USB-Upload)
```

## Projektstruktur

```
Maze_Fahren/
├── include/
│   ├── config.h            Alle Einstellungen: Pins, Fahrzeugmaße, Regler, Labyrinth
│   ├── secrets.example.h   Vorlage für WLAN-/OTA-Zugangsdaten
│   ├── console.h  drive.h  tof.h
├── src/
│   ├── main.cpp            Betriebsarten, Taster, Wandregler, Labyrinthfahrt, Kalibrierung
│   ├── drive.cpp           Motoren, Encoder, geregelte Geradeausfahrt und Drehung
│   ├── tof.cpp             Drei VL53L0X mit Adressvergabe über XSHUT
│   └── console.cpp         Serial + Telnet-Konsole, WLAN und OTA
├── platformio.ini          Build-Umgebungen esp32s3 (USB) und esp32s3_wlan (OTA)
└── Anleitung.md            Inbetriebnahme und Fehlersuche
```

## Bibliotheken

- [pololu/VL53L0X](https://github.com/pololu/vl53l0x-arduino) `^1.3.1` (wird von PlatformIO automatisch installiert)
- Arduino-Framework für ESP32 (`espressif32`)

## Geplant

- Floodfill statt Wandfolger
- Farbsensor für Start- und Zielfeld
- MPU6050 für genaue Drehungen
- Akkuspannungsmessung
- Durchfahren ohne Halt in jeder Zelle
