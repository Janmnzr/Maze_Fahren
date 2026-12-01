#pragma once
// Zugangsdaten. Diese Datei nicht weitergeben.

// Dein WLAN (2,4 GHz, der ESP32 kann kein 5 GHz). Leer lassen ("") = nur eigener Hotspot.
#define WIFI_SSID     "Redmi"
#define WIFI_PASSWORD "12345678"

// Passwort für das Flashen über WLAN. Muss mit --auth=... in platformio.ini übereinstimmen.
#define OTA_PASSWORD  "maze"
