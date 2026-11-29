#pragma once
#include <WiFi.h>

// Webseite fuer den Setup-Modus (WLAN-Pin auf GND).
// Seiten:  /          Konfiguration (Sounds waehlen, Quellen, Motor, ...)
//          /files     Dateien auf der SD-Karte hochladen / loeschen / herunterladen
//          /firmware  Firmware-Update (.bin)
class WebServerManager {
public:
  // startet AP und Webserver
  static void begin(const char* apSsid, const char* apPassword);

  // in loop() aufrufen, bearbeitet anstehende Clients
  static void Webpage();

private:
  static bool running;
};
