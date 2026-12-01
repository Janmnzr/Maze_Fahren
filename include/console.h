#pragma once
// Konsole über USB und WLAN gleichzeitig: Alles, was das Programm ausgibt, geht an den
// Serial Monitor UND an einen per WLAN verbundenen Telnet-Client (Port 23). Befehle werden
// von beiden angenommen. Im Programm statt Serial immer Con verwenden.
//
// WLAN: verbindet sich mit dem WLAN aus secrets.h. Klappt das nicht, öffnet der Roboter einen
// eigenen Hotspot (siehe config.h). Flashen über WLAN mit ArduinoOTA (env esp32s3_wlan).
#include <Arduino.h>

class Console : public Stream {
 public:
  void begin(unsigned long baud);
  size_t write(uint8_t c) override;
  size_t write(const uint8_t *buf, size_t size) override;
  int available() override;
  int read() override;
  int peek() override;
  void flush() override;
  using Print::write;
};

extern Console Con;

namespace net {
void begin();   // WLAN starten (blockiert nicht), am PC-USB nicht automatisch
void start();   // WLAN von Hand starten (Befehl W)
bool onPcUsb(); // hängt am PC (USB-Host erkannt)
bool lowPower(); // Stromsparen nötig: am PC-USB und LOW_POWER_ON_PC_USB in config.h
void update();  // in loop() so oft wie möglich aufrufen
}  // namespace net
