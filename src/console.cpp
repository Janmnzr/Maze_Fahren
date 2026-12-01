#include "console.h"

#include <ArduinoOTA.h>
#include <WiFi.h>

#include "config.h"
#include "drive.h"
#include "secrets.h"

Console Con;

namespace {
WiFiServer telnetServer(23);
WiFiClient telnet;
int telnetSkip = 0;  // Telnet-Steuerzeichen (IAC-Folgen) überspringen
}  // namespace

// ============================ Konsole ============================
void Console::begin(unsigned long baud) { Serial.begin(baud); }

size_t Console::write(uint8_t c) { return write(&c, 1); }

size_t Console::write(const uint8_t *buf, size_t size) {
  Serial.write(buf, size);
  if (telnet && telnet.connected()) telnet.write(buf, size);
  return size;
}

int Console::available() {
  int n = Serial.available();
  if (telnet && telnet.connected()) n += telnet.available();
  return n;
}

int Console::read() {
  if (Serial.available()) return Serial.read();
  while (telnet && telnet.connected() && telnet.available()) {
    int c = telnet.read();
    // Telnet-Programme schicken Verhandlungen (0xFF + 2 Bytes) - nicht als Befehl auswerten
    if (c == 0xFF) {
      telnetSkip = 2;
      continue;
    }
    if (telnetSkip > 0) {
      telnetSkip--;
      continue;
    }
    return c;
  }
  return -1;
}

int Console::peek() {
  if (Serial.available()) return Serial.peek();
  if (telnet && telnet.connected() && telnet.available()) return telnet.peek();
  return -1;
}

void Console::flush() {
  Serial.flush();
  if (telnet && telnet.connected()) telnet.flush();
}

// ============================ WLAN, Telnet, OTA ============================
namespace net {

namespace {
bool servicesUp = false;
bool apMode = false;
uint32_t startMs = 0;
constexpr uint32_t STA_TIMEOUT_MS = 15000;

void startServices() {
  ArduinoOTA.setHostname(WIFI_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    drive::disable();  // Motoren aus, bevor geflasht wird
    Con.println(F("\nOTA: Update startet, Motoren aus ..."));
    if (telnet) telnet.stop();
  });
  ArduinoOTA.onEnd([]() { Serial.println(F("OTA: fertig, Neustart")); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA: Fehler %u\n", (unsigned)e); });
  ArduinoOTA.begin();  // startet auch mDNS: <WIFI_HOSTNAME>.local

  telnetServer.begin();
  telnetServer.setNoDelay(true);
  servicesUp = true;

  IPAddress ip = apMode ? WiFi.softAPIP() : WiFi.localIP();
  Con.printf("WLAN: %s, IP %s, Name %s.local\n", apMode ? "eigener Hotspot" : "verbunden",
             ip.toString().c_str(), WIFI_HOSTNAME);
  Con.printf("      Konsole: Telnet Port 23 | Flashen: env esp32s3_wlan\n");
}

void startAP() {
  apMode = true;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  WiFi.setTxPower(WIFI_TX_POWER);
  Con.printf("WLAN: Hotspot \"%s\" offen (Passwort \"%s\")\n", AP_SSID, AP_PASSWORD);
  startServices();
}

void acceptTelnet() {
  if (!telnetServer.hasClient()) return;
  if (telnet && telnet.connected()) telnet.stop();  // nur ein Client, der neue gewinnt
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  telnet = telnetServer.accept();
#else
  telnet = telnetServer.available();
#endif
  telnet.setNoDelay(true);
  telnetSkip = 0;
  Con.println(F("\n*** Telnet verbunden. H = Hilfe"));
}
}  // namespace

bool started = false;

// Hängt der Roboter am PC (USB-Host erkannt)? Der PC-USB liefert zu wenig Strom für den
// WLAN-Start (Brownout), deshalb dort nur auf Befehl W starten.
bool onPcUsb() {
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  return HWCDC::isPlugged();
#else
  return false;
#endif
}

bool lowPower() { return LOW_POWER_ON_PC_USB && onPcUsb(); }

void start();

void begin() {
  if (!WIFI_ENABLED) return;
  if (lowPower()) {
    Con.println(F("WLAN: aus, weil am PC-USB (zu wenig Strom fuer den WLAN-Start)."));
    Con.println(F("      Mit W trotzdem starten - nur mit Akku/Netzteil/aktivem Hub!"));
    return;
  }
  start();
}

void start() {
  if (!WIFI_ENABLED || started) return;
  started = true;
  WiFi.persistent(false);
  WiFi.setHostname(WIFI_HOSTNAME);
  startMs = millis();
  if (strlen(WIFI_SSID) == 0) {
    startAP();
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setTxPower(WIFI_TX_POWER);
  Con.printf("WLAN: verbinde mit \"%s\" ...\n", WIFI_SSID);
}

void update() {
  if (!WIFI_ENABLED || !started) return;
  if (!servicesUp) {
    if (WiFi.status() == WL_CONNECTED) {
      startServices();
    } else if (millis() - startMs > STA_TIMEOUT_MS) {
      Con.println(F("WLAN: keine Verbindung (SSID/Passwort? 2,4 GHz?) -> eigener Hotspot"));
      startAP();
    }
    return;
  }
  ArduinoOTA.handle();
  acceptTelnet();
}

}  // namespace net
