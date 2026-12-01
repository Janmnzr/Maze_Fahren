#pragma once
// Vorlage für die Zugangsdaten.
// Diese Datei nach include/secrets.h kopieren und dort die eigenen Werte eintragen.
// secrets.h steht in .gitignore und wird nicht auf GitHub hochgeladen.

// Dein WLAN (2,4 GHz, der ESP32 kann kein 5 GHz). Leer lassen ("") = nur eigener Hotspot.
#define WIFI_SSID     ""
#define WIFI_PASSWORD ""

// Passwort für das Flashen über WLAN. Muss mit --auth=... in platformio.ini übereinstimmen.
#define OTA_PASSWORD  "maze"
