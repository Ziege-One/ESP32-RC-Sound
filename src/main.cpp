/*
   ESP32-RC-Sound
   Ziege-One (Der RC-Modellbauer)
 
 ESP32 + SD + S2I Audio

 /////Pin Belegung////
 GPIO 13: Wifi Pin
 GPIO 14:               Input 3 (V2)
 GPIO 27:               Input 4 (V2)
 GPIO 33:               Input 5 (V2) 
 GPIO 32:               Input 6 (V2) 
 GPIO 15: 
 GPIO 16: Input 1 (V1)  Input 1 (V2)
 GPIO 17: Input 2 (V1)  Input 2 (V2)
 GPIO 22: Input 3 (V1)
 GPIO 00: Input 4 (V1)
 GPIO 02: Input 5 (V1)
 GPIO 04: Input 6 (V1)

 GPIO 05: SD_CS
 GPIO 18: SD_CLK  
 GPIO 19: SD_MISO
 GPIO 23: SD_MOSI

 GPIO 21: I2S_DOUT
 GPIO 25: I2S_LRC
 GPIO 26: I2S_BCLK

 */

// ======== ESP32-RC-Sound =======================================

#include <Arduino.h>
#include <SD.h>
#include <LittleFS.h>
#include "driver/gpio.h"      // gpio_get_level() fuer die ISR
#include "I2S_Audio.h"
#include <WiFi.h>             // WLAN-Funktionalität für ESP32
#include "sbus.h"
#include "crsf_esp32.h"       // CRSF-Protokoll (Crossfire) für serielle Übertragung

#include "config.h"           // Eigene Konfigurationsdatei (Version, Pins, Optionen)
#include "WebServerManager.h" // Webseite 

// Forward declarations for functions used before their definitions.
void Config();
void SDCardInit();
void LoadFiles();
void ebenenFunction();
void einkanalFunction(uint16_t channel);
void einkanalFunctionCRSF();
float floatMap(float x, float in_min, float in_max, float out_min, float out_max);
int pwmPulse(int idx);
void pwmAttach(int idx);
void pwmAttachConfigured();
float ramp_throttle(float throttle_new);
bool soundsIdle();
bool releaseSoundFiles();
void applySoundFiles();
uint8_t compressSwitches(uint16_t state);

// Software Version
uint16_t Version = 42;        // 101 entspricht 1.01
char versionString[6];        // Zeichenkette zur Anzeige der Version

bool Source_Start_Sound_OK[9] = {false, false, false, false, false, false, false, false, false};// Source_Start_Sound 1-9 Quellen OK (SBUS oder PWM vorhanden)
bool Sound_on[9] = {false, false, false, false, false, false, false, false, false};        // Sound starten 1-9
bool Sound_play[9] = {false, false, false, false, false, false, false, false, false};      // Sound spielt 1-9
bool Sound_on_web[9] = {false, false, false, false, false, false, false, false, false};    // Sound starten über Webinterface 1-9

bool Sound_on_Motor;       // Sound Motor starten
bool Sound_on_Motor_state; // Sound Motor Toggle Speicher

// EinKanalModus
int Einkanal_RC_System_boot;                          // Bootstatus des RC-Systems
uint16_t einkanal_Data;   // Daten für die Ausgänge
uint16_t einkanal_SpeicherWM = 0;   // Speicher WM

//EbenenUmschaltung
int Source_Ebenen_Um_Kanal_wert = 0;
int Source_Ebenen_Kanal_wert = 0;
uint16_t ebenenkanal_Data = 99;         // Daten für die Ausgänge 

// SD Card 
#define SD_CS 5 // SD Card chip select

// I2S Audio
#define I2S_DOUT 21 // i2S Data out oin
#define I2S_BCLK 26 // Bit clock
#define I2S_LRC  25 // Left/Right clock, also known as Frame clock or word select

// Pins zuweisen 
volatile unsigned char WifiPin = 13;
volatile unsigned char LedPin = 2;
volatile unsigned char Input_Pin[6]  ={16, 17, 22, 0, 2, 4}; // Pin-Eingang

// Motor
bool engine_break;
unsigned long shutdown_timer;
volatile uint8_t engine_State = 0;                        // Motor Status 
enum Engine_State                                         // Motor Status enum
{
  OFF,
  STARTING,
  RUNNING,
  STOPPING,
};

// Ramp
unsigned long previousTime_ramp = 0;         // Previous time
float last_throttle = 0;
// int throttle_ramp = 20;       // max change of throttle in one Second
float throttle;      
// int throttle_dead_band = 10;  //Totband Gas

// Wlan Einstellungen AP Modus
const char* ssid     = "ESP32-RC-Sound";
const char* password = "123456789";

//Timer Zeiten
unsigned long currentTime = millis();   // Aktuelle Zeit
unsigned long previousTime = 0;         // Previous time
//const long timeoutTime = 2000;          // Define timeout time in milliseconds (example: 2000ms = 2s)

// SBUS
bfs::SbusRx sbus_rx(&Serial2,16, 27,true); // Sbus auf Serial2

bfs::SbusData sbus_data;

bool BUS_OK = false;

// CRSF-Kommunikation
CRSF crsf;                                   // Instanz für CRSF-Protokoll (Crossfire)

// Multiswitch-Kommandos (CRSF Payload-Codes)
#define MWset   0x01   // Setzen eines einzelnen Schalters
#define MWprop  0x02   // Propeller-/Eigenschaftsbefehl
#define MWset4  0x07   // Setzen von 4 Schaltern gleichzeitig
#define MWset4m 0x09   // Setzen von 4 Schaltern mit Maske

// CRSF-Kommandobereich für Multiswitch
#define Multiswitch 0xA1   // Kennung für Multiswitch-Kommandos

//Kanalwert Speicher SBUS oder CRSF
uint16_t channel_output[16];

// I2S 
I2S_Class I2SAudio(I2S_LRC, I2S_BCLK, I2S_DOUT, I2S_NUM_0);

// Sounds: Dateinamen kommen aus der Config (config.Sound_File[]), werden in setup() gesetzt
Wav_Class Sound_loop("");
Wav_Class Sound_shut("");
Wav_Class Sound_start("");
Wav_Class Sound1("");
Wav_Class Sound2("");
Wav_Class Sound3("");
Wav_Class Sound4("");
Wav_Class Sound5("");
Wav_Class Sound6("");
Wav_Class Sound7("");
Wav_Class Sound8("");

// Zuordnung wie config.Sound_File[]: 0 = Start, 1 = Loop, 2 = Shutdown, 3..10 = Sound 1..8
Wav_Class* SoundObj[SOUND_FILE_COUNT] = {
  &Sound_start, &Sound_loop, &Sound_shut,
  &Sound1, &Sound2, &Sound3, &Sound4, &Sound5, &Sound6, &Sound7, &Sound8
};
Wav_Class* SoundSlot[8] = {
  &Sound1, &Sound2, &Sound3, &Sound4, &Sound5, &Sound6, &Sound7, &Sound8
};

volatile bool reloadSounds = false;   // von der Webseite gesetzt: Dateien neu zuordnen/laden

// PWM lesen mit Interrupt
volatile unsigned int PWM_pulse_width[6] = {3000, 3000, 3000, 3000, 3000, 3000};  
volatile unsigned int PWM_prev_time[6] = {0, 0, 0, 0, 0, 0}; 


// Gueltige Pulsweite eines PWM-Eingangs (µs) oder 0, wenn kein Signal anliegt
// (keine Flanke in den letzten 100 ms oder Pulsweite ausserhalb 500..2600 µs)
#define PWM_TIMEOUT_US 100000UL
int pwmPulse(int idx)
{
  if (idx < 0 || idx > 5) return 0;
  unsigned int width = PWM_pulse_width[idx];
  unsigned int last  = PWM_prev_time[idx];
  if ((unsigned int)micros() - last > PWM_TIMEOUT_US) return 0;
  if (width < 500 || width > 2600) return 0;
  return width;
}

// Eine gemeinsame ISR fuer alle 6 PWM-Eingaenge, der Index kommt als Argument
void IRAM_ATTR ISR_PWM(void *arg) {
  const uint32_t i   = (uint32_t)(uintptr_t)arg;
  const uint32_t now = micros();
  if (gpio_get_level((gpio_num_t)Input_Pin[i])) {
    // Steigende Flanke → Startzeit speichern
    PWM_prev_time[i] = now;
  } else {
    // Fallende Flanke → Pulsweite berechnen
    PWM_pulse_width[i] = now - PWM_prev_time[i];
  }
}

// PWM-Interrupt fuer Eingang idx (0..5) einmalig aktivieren
static bool pwmAttached[6] = {false, false, false, false, false, false};
void pwmAttach(int idx) {
  if (idx < 0 || idx > 5 || pwmAttached[idx]) return;
  attachInterruptArg(digitalPinToInterrupt(Input_Pin[idx]), ISR_PWM, (void *)(uintptr_t)idx, CHANGE);
  pwmAttached[idx] = true;
}

// Alle PWM-Eingaenge aktivieren, die in der Config verwendet werden
void pwmAttachConfigured() {
  for (int x = 0; x <= 8; x++) {
    const int s = config.Source_Start_Sound[x];
    if (s >= 40 && s < 46) pwmAttach(s - 40);        // PWM Pin Low
    else if (s >= 50 && s < 56) pwmAttach(s - 50);   // PWM Pin High
  }
  if (config.Source_Speed_Sound_0   >= 20 && config.Source_Speed_Sound_0   < 26) pwmAttach(config.Source_Speed_Sound_0 - 20);
  if (config.Source_Ebenen_Um_Kanal >= 20 && config.Source_Ebenen_Um_Kanal < 26) pwmAttach(config.Source_Ebenen_Um_Kanal - 20);
  if (config.Source_Ebenen_Kanal    >= 20 && config.Source_Ebenen_Kanal    < 26) pwmAttach(config.Source_Ebenen_Kanal - 20);
}

// ======== Setup =======================================
void setup()
{
  Serial.begin(115200); // Used for info/debug

  loadConfig();    // Einstellung laden

  // Prüfen, welches RC-System konfiguriert ist
  if (config.Einkanal_RC_System == 4) { // 4 = ELRS (CRSF-Protokoll)
    // CRSF-Schnittstelle initialisieren:
    // Übergabe: HardwareSerial-Instanz & RX/TX-Pins für das Crossfire-Modul
    crsf.init_crsf(&Serial1, 16, 22); //!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!testen
  } else {
    // Andernfalls SBUS-Kommunikation starten
    sbus_rx.Begin();
  } 

  // Config Modus
  if (config.Hardware_Config == 0)
  {
    Serial.print("Config V1");
    Input_Pin[0] = 16; // Pin-Eingang
    Input_Pin[1] = 17; // Pin-Eingang
    Input_Pin[2] = 22; // Pin-Eingang
    Input_Pin[3] =  0; // Pin-Eingang
    Input_Pin[4] =  2; // Pin-Eingang
    Input_Pin[5] =  4; // Pin-Eingang
  }
  else if (config.Hardware_Config == 1)
  {
    Serial.print("Config V2");
    Input_Pin[0] = 16; // Pin-Eingang
    Input_Pin[1] = 17; // Pin-Eingang
    Input_Pin[2] = 14; // Pin-Eingang
    Input_Pin[3] = 27; // Pin-Eingang
    Input_Pin[4] = 32; // Pin-Eingang
    Input_Pin[5] = 33; // Pin-Eingang 
  }

  pinMode(WifiPin, INPUT_PULLUP);
  //pinMode(LedPin, OUTPUT);

  //pinMode(Input_Pin[0], INPUT_PULLUP); 
  pinMode(Input_Pin[1], INPUT_PULLUP); 
  pinMode(Input_Pin[2], INPUT_PULLUP);    
  pinMode(Input_Pin[3], INPUT_PULLUP);    
  pinMode(Input_Pin[4], INPUT_PULLUP); 
  pinMode(Input_Pin[5], INPUT_PULLUP);

  pwmAttachConfigured();   // PWM-Interrupts einmalig aktivieren

  SDCardInit();
  I2SAudio.begin();   // I2S-Treiber + Audio-Task starten (mischt ab jetzt selbststaendig)
  for (int i = 0; i < SOUND_FILE_COUNT; i++) {
    SoundObj[i]->FileName = config.Sound_File[i];
  }
  LoadFiles();  // lade Wave Dateien

  if (!digitalRead(WifiPin)) // Setup Modus
  {
    //digitalWrite(LedPin, HIGH);  
    Serial.print("AP (Zugangspunkt) einstellen…");
    WebServerManager::begin(ssid, password); // SSID, Passwort
  }
  else
  {
    Serial.println("Kein AP-Normalmodus");  
  }

  // Bootstatus des RC-Systems speichern
  Einkanal_RC_System_boot = config.Einkanal_RC_System;

  // Versionsnummer als Zeichenkette formatieren (z. B. 1.01)
  sprintf(versionString, "%d.%02d", Version / 100, Version % 100);
}


// ======== Loop =======================================
void loop()
{
  currentTime = millis();           // Aktuelle Zeit erneuern
  
  if (!digitalRead(WifiPin))        // Setup Modus
  {     
    WebServerManager::Webpage();                      // Webseite laden
  }
  
  // Prüfen, ob das RC-System beim Booten auf ELRS (CRSF) gesetzt wurde
  if (Einkanal_RC_System_boot == 4) { // ELRS (CRSF)
  
    // CRSF-Pakete vom Empfänger lesen (z. B. Link-Status, Telemetrie, Steuerbefehle)
    crsf.read_packets(0);  // Parameter 0 = keine Debug-Ausgabe

    BUS_OK = true;                 // SBUS ist vorhanden
    
    // Prüfen, ob ein direkter Gerätebefehl empfangen wurde
    if (crsf.getDeviceCommandReplyPending())
    {
      // Rückmeldeflag zurücksetzen, damit der Befehl nicht mehrfach verarbeitet wird
      crsf.setDeviceCommandReplyPending(false);

      // Funktion zur Verarbeitung des CRSF-Kommandos aufrufen
      einkanalFunctionCRSF();
    }
    
    //Kanal Werte in den Speicher legen
    for (int i = 0; i < 16; i++) {
    channel_output[i] = crsf.get_crfs_channels(i); 
    } 

  } else {
    // SBUS-Modus (klassische RC-Signale)
    if (sbus_rx.Read()) {                 // Prüfen, ob neue SBUS-Daten vorliegen
      sbus_data = sbus_rx.data();         // SBUS-Datenstruktur aktualisieren
      BUS_OK = true;                 // SBUS ist vorhanden
      if (sbus_data.failsafe) {           // Falls Failsafe aktiv → Ausgänge ausschalten
         //Output(0);                       // Alle Ausgänge auf 0 setzen
      }
      else
      {
        if (config.Einkanal_mode != 999 && config.Einkanal_Channel >= 0 && config.Einkanal_Channel < 16) // Einkanal aktiviert
        {
          // SBUS-Kanalwert auslesen und in interne Datenstruktur codieren
          einkanalFunction(sbus_data.ch[config.Einkanal_Channel]);             // Einkanal auswerten     
        }  
      }

      //Kanal Werte in den Speicher legen
      for (int i = 0; i < 16; i++) {
      channel_output[i] = sbus_data.ch[i]; 
      } 

    }
  } 

  Config();                         // Einstellungen anwenden

  if (currentTime > 5000)  //Startup warte eben 5 Sekunden
  {
    ebenenFunction();


  // Dateien neu zuordnen, sobald nichts mehr spielt (Webseite hat Auswahl geaendert / Datei getauscht)
  if (reloadSounds && soundsIdle())
  {
    applySoundFiles();
    reloadSounds = false;
  }

  for (int i = 0; i < 8; i++)            // Sound 1-8
  {
    Wav_Class &snd = *SoundSlot[i];
    const int n = i + 1;                 // Index in Sound_on / Sound_play / config

    if (Sound_on[n] or Sound_on_web[n])  // Spiele Sound n
    {
      if (not Sound_play[n])
      {
        Sound_play[n] = true;
        Sound_on_web[n] = false;
        if (config.Sound_File[n + 2][0] != 0)   // Datei zugewiesen?
        {
          snd.LoadWavFile();
          snd.Volume = config.Volumen_Sound[n];
          if (config.Mode_Sound[n] == 1)        // Repeat ?
          {
            snd.RepeatForever = true;
          }
          if (snd.FileOK)                       // Datei konnte geoeffnet werden
          {
            I2SAudio.Play(&snd);
          }
        }
      }
    }
    else
    {
      snd.RepeatForever = false;

      if (config.Mode_Sound[n] == 2 and Sound_play[n]) // Tippbetrieb ?
      {
        I2SAudio.Stop(&snd);
      }

      if (not snd.Playing and Sound_play[n])
      {
        snd.UnLoadWavFile();
        Sound_play[n] = false;
      }
    }
  }

  if (Sound_on[0] == true && !Sound_on_Motor_state && config.engine_on_toggle) {
    Sound_on_Motor = !Sound_on_Motor; // Toggle Motor Sound On
    Sound_on_Motor_state = true; 
  }
  else if (Sound_on[0] == false && Sound_on_Motor_state && config.engine_on_toggle) {
    Sound_on_Motor_state = false; 
  }
  else if (!config.engine_on_toggle) {
    Sound_on_Motor = Sound_on[0];
  }

	  // Motor ON OFF
  if (((Sound_on_Motor or Sound_on_web[0]) and not engine_break and not Sound_play[0]) or (throttle > 0 and engine_break and not Sound_play[0]) or (throttle > 0 and Sound_play[0])) //on
  {
	  Sound_play[0] = true;
	  shutdown_timer = millis();
	}  
  if (not Sound_on_Motor and not Sound_on_web[0]) //off
	{
	   Sound_play[0] = false;
	   engine_break = false;
	}
  if ((millis() - shutdown_timer) > (config.shutdowndelay * 1000) && Sound_play[0] && (config.shutdowndelay > 0)) //off über shutdown_timer
  {
	   Sound_play[0] = false;
	   engine_break = true;
  }	  

   switch (engine_State) {       // Motor Schrittkette
    case OFF:
      if (Sound_play[0])
      {
        Sound_start.Volume = config.Volumen_Sound[0];
        if (Sound_start.FileOK) I2SAudio.Play(&Sound_start);
        engine_State = STARTING;
      }
      break;
    case STARTING:
      if (not Sound_start.Playing)
      {
        throttle = 0;
        last_throttle = 0;
        Sound_loop.RepeatForever = true;
        Sound_loop.Volume = config.Volumen_Sound[0];
        if (Sound_loop.FileOK) I2SAudio.Play(&Sound_loop);
        engine_State = RUNNING;
      }
      break;
    case RUNNING:
      if (not Sound_play[0])
      {
        throttle = 0;
        if (last_throttle == 0)
        {
          Sound_loop.RepeatForever = false;
          I2SAudio.Stop(&Sound_loop);    // nur Motor-Loop stoppen, Effekt-Sounds laufen weiter
          engine_State = STOPPING;
        }
      }
      break;
    case STOPPING:
      if (not Sound_loop.Playing)
      {
        Sound_loop.RepeatForever = false;
        Sound_shut.Volume = config.Volumen_Sound[0];
        if (Sound_shut.FileOK) I2SAudio.Play(&Sound_shut);
        engine_State = OFF;
      }
      break;
  }

  // Geschwindigkeit Rampe und Sound Anpassung
  throttle = ramp_throttle(throttle);
  Sound_loop.Speed = floatMap(throttle, 0, 100, config.Min_Speed_Sound_0, config.Max_Speed_Sound_0) / 100;
  }
}

//------------------------------------------------------------------------------------------------------------------------

// ======== Intput  =======================================
void Config() {
  // Quelle für Sound Start 1-9 (Throttle; Sound1-8)
  int duration; //Impulslänge für PWM
  for(int x = 0; x <=8; x++)     // Throttle; Sound1-8
  {
    Source_Start_Sound_OK[x] = false; //Reset Ok
    if (config.Source_Start_Sound[x] < 20)  //SBUS L 
    {
      if (BUS_OK) // SBUS OK?
      {
        Source_Start_Sound_OK[x] = true;
        if (channel_output[config.Source_Start_Sound[x]] < 624)
        {
          Sound_on[x] = true;
        }
        else
        {
          Sound_on[x] = false;
        }
      }  
    }
    else if (config.Source_Start_Sound[x] < 40)  //SBUS H 
    {
      if (BUS_OK) // SBUS OK?
      {
        Source_Start_Sound_OK[x] = true;
        if (channel_output[config.Source_Start_Sound[x]-20] > 1424)
        {
          Sound_on[x] = true;
        }
        else
        {
          Sound_on[x] = false;
        }
      }    
    }
    else if (config.Source_Start_Sound[x] < 50)  //PWM Pin L
    {
      pwmAttach(config.Source_Start_Sound[x]-40);   // nur falls ueber Webseite neu gewaehlt
      duration = pwmPulse(config.Source_Start_Sound[x]-40);
      if (duration > 0) // PWM OK?
      {
        duration = map(duration, config.PWM_scale_min , config.PWM_scale_max , 0, 100); //PWM scalieren von 0-100
        Source_Start_Sound_OK[x] = true;      
        if (duration < 25)
        {
          Sound_on[x] = true;
        }
        else
        {
          Sound_on[x] = false;
        }
      }
    }  
    else if (config.Source_Start_Sound[x] < 60)  //PWM Pin H
    {
      pwmAttach(config.Source_Start_Sound[x]-50);   // nur falls ueber Webseite neu gewaehlt
      duration = pwmPulse(config.Source_Start_Sound[x]-50);
      if (duration > 0) // PWM OK?
      {
        duration = map(duration, config.PWM_scale_min , config.PWM_scale_max , 0, 100); //PWM scalieren von 0-100
        Source_Start_Sound_OK[x] = true;  
        if (duration > 75)
        {
          Sound_on[x] = true;
        }
        else
        {
          Sound_on[x] = false;
        }
      }
    }      
    else if (config.Source_Start_Sound[x] < 70)   //Pin Input
    {
      Source_Start_Sound_OK[x] = true;
      Sound_on[x] = not digitalRead(Input_Pin[config.Source_Start_Sound[x]-60]);
    }
    else if (config.Source_Start_Sound[x] < 80)      //Einkanal
    {
      if (BUS_OK) // SBUS OK?
      {
        Source_Start_Sound_OK[x] = true;
        if (bitRead (einkanal_Data ,(config.Source_Start_Sound[x]-70))) // Abfrage für Ausgang
        {
          Sound_on[x] = true;
        }
        else
        {
          Sound_on[x] = false;
        }
      }  
    } 
    else if (config.Source_Start_Sound[x] < 110)      //Ebenen Umschaltung
    {
      if ((config.Source_Start_Sound[x]-80) == ebenenkanal_Data)
      {
        Sound_on[x] = true;
      }
      else
      {
        Sound_on[x] = false;
      }
    }
        else if (config.Source_Start_Sound[x] < 201)      //Dauer an
    {
      Sound_on[x] = true;
    }
    else // Nichts
    {
      Sound_on[x] = false;
    }    
  }
  // Quelle Speed Sound 1 (throttle)
  
  if (config.Source_Speed_Sound_0 < 20)  //SBUS Input 
  {
    throttle = constrain(map(channel_output[config.Source_Speed_Sound_0], 82, 1900, 0, 100), 0, 100);
  }
  else if (config.Source_Speed_Sound_0 < 26) //PWM
  {
    pwmAttach(config.Source_Speed_Sound_0-20);   // nur falls ueber Webseite neu gewaehlt
    duration = pwmPulse(config.Source_Speed_Sound_0-20);
    if (duration > 0) // PWM OK?
    {
      throttle = constrain(map(duration, config.PWM_scale_min , config.PWM_scale_max , 0, 100), 0, 100); //PWM scalieren von 0-100
    }
    else
    {
      throttle = config.throttle_mode ? 50 : 0;  // kein Signal -> Neutral / Standgas
    }
  }
  else // Deaktiviert (999)
  {
    throttle = 0;
  }

  if (config.throttle_mode) //vor und Zurück
  {
    if (throttle > 50 + config.throttle_dead_band) // Totband
    {
      throttle = map(throttle, 50 + config.throttle_dead_band, 100, 0, 100);
    }
    else if (throttle < 50 - config.throttle_dead_band) // Totband
    {
      throttle = map(throttle, 50 - config.throttle_dead_band, 0, 0, 100);
    }
    else
    {
      throttle = 0;
    }
  }  
  else
  {
    if (throttle > config.throttle_dead_band) // Totband
    {
      throttle = map(throttle, config.throttle_dead_band, 100, 0, 100);
    }
    else
    {
      throttle = 0;
    }	 
  }  
  //Serial.println(" ");
}

// ======== Float Map  =======================================
float floatMap(float x, float in_min, float in_max, float out_min, float out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ======== SD Card Init  =======================================
// SD-Karte gesteckt -> WAV-Dateien von der SD, sonst vom LittleFS (interner Flash)
bool sdCardActive = false;    // true = SD-Karte wird benutzt, false = LittleFS

void SDCardInit()
{
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH); // SD-Karte auswählen, muss GPIO 5 verwenden (ESP32 )
  // Parameter: CS-Pin, SPI-Instanz, Frequenz, Mountpoint ("/sd"), Max. Dateien
  // Max. Dateien: 11 Sounds gleichzeitig + 1 fuer Upload/Download/Pruefung
  // Zuerst schnell (20 MHz, noetig fuer mehrere Sounds / hohe Motordrehzahl), sonst 4 MHz als Rueckfall
  if (SD.begin(SD_CS, SPI, 20000000, "/sd", SOUND_FILE_COUNT + 1))
  {
    Serial.println("SD-Karte mit 20 MHz");
    sdCardActive = true;
  }
  else
  {
    SD.end();
    if (SD.begin(SD_CS, SPI, 4000000, "/sd", SOUND_FILE_COUNT + 1))
    {
      Serial.println("SD-Karte mit 4 MHz (Rueckfall) - bei Aussetzern Karte/Verkabelung pruefen");
      sdCardActive = true;
    }
    else
    {
      SD.end();
    }
  }

  if (sdCardActive && SD.cardType() == CARD_NONE)   // Sicherheitshalber: Mount ok, aber keine Karte
  {
    SD.end();
    sdCardActive = false;
  }

  if (sdCardActive)
  {
    I2S_AudioFS = &SD;
    return;
  }

  // Keine SD-Karte -> LittleFS (Partition "spiffs"), beim ersten Start wird formatiert
  Serial.println("Keine SD-Karte - verwende LittleFS (interner Flash)");
  I2S_AudioFS = &LittleFS;
  if (!LittleFS.begin(true, "/littlefs", SOUND_FILE_COUNT + 1))
  {
    Serial.println("Fehler: LittleFS konnte nicht gemountet werden!");
  }
}

// ======== LoadFiles  =======================================
// Motor-Sounds (Start/Loop/Shutdown) bleiben dauerhaft geoeffnet
void LoadFiles()
{
  for (int i = 0; i < 3; i++)
  {
    SoundObj[i]->FileOK = false;
    if (config.Sound_File[i][0] != 0)
    {
      SoundObj[i]->LoadWavFile();
    }
  }
}

// ======== Sound-Dateien: nichts spielt gerade?  =======================================
bool soundsIdle()
{
  if (engine_State != OFF) return false;
  for (int i = 0; i < SOUND_FILE_COUNT; i++)
  {
    if (SoundObj[i]->Playing) return false;
  }
  for (int n = 1; n <= 8; n++)
  {
    if (Sound_play[n]) return false;
  }
  return true;
}

// Alle Dateien schliessen (vor Upload / Loeschen auf der SD). false = es spielt gerade etwas.
bool releaseSoundFiles()
{
  if (!soundsIdle()) return false;
  for (int i = 0; i < SOUND_FILE_COUNT; i++)
  {
    SoundObj[i]->UnLoadWavFile();
    SoundObj[i]->FileOK = false;
  }
  reloadSounds = true;      // danach neu zuordnen
  return true;
}

// Dateinamen aus der Config uebernehmen und Motor-Sounds neu laden
void applySoundFiles()
{
  for (int i = 0; i < SOUND_FILE_COUNT; i++)
  {
    SoundObj[i]->UnLoadWavFile();
    SoundObj[i]->FileOK = false;
    SoundObj[i]->FileName = config.Sound_File[i];
  }
  LoadFiles();
}

// ======== Rampe Throttle  =======================================
// Rampe need (currentTime as millis(); unsigned long previousTime_ramp as timesaver; float last_throttle as throttlesaver; float throttle_ramp as ramp per Second)
float ramp_throttle(float throttle_new)
{
     unsigned long RampTime = currentTime - previousTime_ramp;
     previousTime_ramp = currentTime;
   //  Serial.print("RampTime ms : ");
   //  Serial.println(RampTime);
     float throttle_ramp_f = config.throttle_ramp;
     float throttle_ramp_now = (throttle_ramp_f / 1000) * RampTime;
     if (throttle_new > last_throttle)          //throttel go up
    {
        if (last_throttle + throttle_ramp_now < throttle)
        {
          throttle_new = last_throttle + throttle_ramp_now;
        }
        else
        {
          throttle_new = throttle_new;
        }
    }
    else                                   //throttel go down
    {
        if (last_throttle - throttle_ramp_now > throttle)
        {
          throttle_new = last_throttle - throttle_ramp_now;
        }
        else
        {
          throttle_new = throttle_new;
        }
    }
    last_throttle = throttle_new;
    return throttle_new;
}

// ======== Einkanal  SBUS =======================================
void einkanalFunction(uint16_t channel) {
    einkanal_Data = channel;

  if (config.Einkanal_mode == 0) 
  { 

    if (config.Einkanal_RC_System == 0) {
      einkanal_Data = einkanal_Data  / 8;
      einkanal_Data = einkanal_Data; 
    }

    if (config.Einkanal_RC_System == 1) {    
      if (einkanal_Data < 206) { einkanal_Data = 206;}
     if (einkanal_Data > 1837) { einkanal_Data= 1837;}
     einkanal_Data = einkanal_Data - 206 ;
     einkanal_Data = (einkanal_Data * 10);
     einkanal_Data = einkanal_Data + 20;  
     einkanal_Data = einkanal_Data  / 8;
     einkanal_Data = einkanal_Data  / 8;
    } 
  
    if (config.Einkanal_RC_System == 2) {
      long einkanal_Data2;
      float einkanal_Data3;
      einkanal_Data3 = einkanal_Data - 172;
      einkanal_Data3 = einkanal_Data3 + 1.5;
      einkanal_Data3 = einkanal_Data3 * 0.155677655677655;
      einkanal_Data2 = einkanal_Data3;
      einkanal_Data = einkanal_Data2;
    }
  }

  if (config.Einkanal_mode > 9) 
  {
    uint16_t n;
    uint8_t  v;
    if (config.Einkanal_RC_System == 0) //FrSky
    {
      n = (channel >= 172) ? (channel - 172 + 1)  : 0;
      v = (n >> 4);
    }
    if (config.Einkanal_RC_System == 1) //FlySky
    {
      n = (channel >= 220) ? (channel - 220) : 0;
      uint16_t n2 = n + (n >> 6);
      v = (n2 >> 4);
    }
    if (config.Einkanal_RC_System == 2) //ELRS
    {
      n = (channel >= 172) ? (channel - 172)  : 0;
      v = (n >> 4);
    }    
    if (config.Einkanal_RC_System == 3) //Hott
    {
      n = (channel >= 205) ? (channel - 205)  : 0;
      v = (n >> 4);
    }    
    //uint16_t n = (channel >= 220) ? (channel - 220) : 0;
    //uint8_t  v = (n >> 4);
    uint8_t address = (v >> 4) & 0b11;
    uint8_t sw      = (v >> 1) & 0b111;
    uint8_t state   = v & 0b1;

    if (address == (config.Einkanal_mode - 10))  // Adresse ?
    {
      bitWrite(einkanal_SpeicherWM, sw, state);
    }

    einkanal_Data = einkanal_SpeicherWM;  // Verschiebe zum Output
  }
 
}

// ======== Einkanal  CRSF =======================================
void einkanalFunctionCRSF() {
  // Lese den CRSF-Befehl aus dem internen Buffer:
  // Byte 5 = Realm (z. B. 0xA1 für MultiSwitch)
  // Byte 6 = Command (z. B. 0x01, 0x07, 0x09, 0x02)
  uint8_t WMcode  = crsf.get_crfs_buffer(5);
  uint8_t command = crsf.get_crfs_buffer(6);
        
  // Prüfen, ob der Befehl zum Realm 0xA1 (Multiswitch) gehört
  if (WMcode == Multiswitch) {
    switch (command) {

        // ===== Fall 0x07: MWset4 =====
        // Setzt 8 Schalter mit jeweils 4 Zuständen
        // Payload: 1 Byte Adresse + 2 Byte Zustand
        case MWset4: {
            uint8_t address = crsf.get_crfs_buffer(7); // Switch-Adresse auslesen
            // Nur reagieren, wenn die Adresse mit der Moduladresse übereinstimmt
            if (address == config.modul_adress) {
              // Zustand aus zwei Bytes zusammensetzen (High + Low)
              uint16_t state = (crsf.get_crfs_buffer(8) << 8) + crsf.get_crfs_buffer(9);
              // Ausgabe entsprechend dem komprimierten Zustand setzen (PWM)
              einkanal_Data = (compressSwitches(state));
            }  
            break; 
        }
                    
        // ===== Fall 0x09: MWset4m =====
        // Setzt mehrere 4-Zustands-Schalter mit unterschiedlichen Adressen
        // Payload: <count> × [ <address> <stateH> <stateL> ]
        case MWset4m: {
            int8_t count = crsf.get_crfs_buffer(7); // Anzahl der Gruppen
            uint8_t  address[count];                // Array für Adressen
            uint16_t state[count];                  // Array für Zustände

            // Schleife über alle Gruppen
            for(uint8_t i = 0; i < count; ++i) {
              // Adresse der Gruppe auslesen
              address[i] = crsf.get_crfs_buffer(8 + (3 * i));
              // Nur reagieren, wenn Adresse mit Moduladresse übereinstimmt
              if (address[i] == config.modul_adress) {
                // Zustand aus High- und Low-Byte zusammensetzen
                state[i] = (crsf.get_crfs_buffer(9 + (3 * i)) << 8) + crsf.get_crfs_buffer(10 + (3 * i));
                // Ausgabe entsprechend dem komprimierten Zustand setzen (PWM)
                einkanal_Data = (compressSwitches(state[i]));
              }
            }
            break; 
        }
    }
  }  
}

// Funktion zur Komprimierung von 16-Bit Switch-Zuständen auf ein 8-Bit Ergebnis
// Jeder Schalter hat 4 mögliche Zustände (2 Bits), wir extrahieren jeweils nur das "aktiv"-Bit.
// Ergebnis: 8 Schalter → 8 Bits in einem Byte.
uint8_t compressSwitches(uint16_t state) {
    uint8_t result = 0;
    result |= ((state >> 0) & 0x1) << 0;    // Switch 1: Bits 0–1 → wir nehmen Bit 0 und setzen es auf Position 0 im Ergebnis
    result |= ((state >> 2) & 0x1) << 1;    // Switch 2: Bits 2–3 → wir nehmen Bit 2 und setzen es auf Position 1
    result |= ((state >> 4) & 0x1) << 2;    // Switch 3: Bits 4–5 → wir nehmen Bit 4 und setzen es auf Position 2
    result |= ((state >> 6) & 0x1) << 3;    // Switch 4: Bits 6–7 → wir nehmen Bit 6 und setzen es auf Position 3    
    result |= ((state >> 8) & 0x1) << 4;    // Switch 5: Bits 8–9 → wir nehmen Bit 8 und setzen es auf Position 4   
    result |= ((state >> 10) & 0x1) << 5;   // Switch 6: Bits 10–11 → wir nehmen Bit 10 und setzen es auf Position 5  
    result |= ((state >> 12) & 0x1) << 6;   // Switch 7: Bits 12–13 → wir nehmen Bit 12 und setzen es auf Position 6   
    result |= ((state >> 14) & 0x1) << 7;   // Switch 8: Bits 14–15 → wir nehmen Bit 14 und setzen es auf Position 7
    return result;   // Ergebnis zurückgeben: jedes Bit repräsentiert einen Schalter (0 = aus, 1 = an)
}

// ======== EbenenUmschaltung  =======================================
void ebenenFunction() {
  // Kanalwert lesen
  Source_Ebenen_Um_Kanal_wert = 1;
  Source_Ebenen_Kanal_wert = 0;
  if (config.Source_Ebenen_Um_Kanal < 20)  //SBUS Input 
  {
    Source_Ebenen_Um_Kanal_wert = map(channel_output[config.Source_Ebenen_Um_Kanal], 207, 1833, 0, 100);
  }
  else if (config.Source_Ebenen_Um_Kanal < 30) //PWM
  {
    pwmAttach(config.Source_Ebenen_Um_Kanal-20);   // nur falls ueber Webseite neu gewaehlt
    int pulse = pwmPulse(config.Source_Ebenen_Um_Kanal - 20);
    if (pulse > 0) Source_Ebenen_Um_Kanal_wert = constrain(map(pulse, 938, 2063, 0, 100), 0, 100);
  }

  if (config.Source_Ebenen_Kanal < 20)  //SBUS Input 
  {
    Source_Ebenen_Kanal_wert = map(channel_output[config.Source_Ebenen_Kanal], 207, 1833, 0, 100);
  }
  else if (config.Source_Ebenen_Kanal < 30) //PWM
  {
    pwmAttach(config.Source_Ebenen_Kanal-20);   // nur falls ueber Webseite neu gewaehlt
    int pulse = pwmPulse(config.Source_Ebenen_Kanal - 20);
    if (pulse > 0) Source_Ebenen_Kanal_wert = constrain(map(pulse, 938, 2063, 0, 100), 0, 100);
  }
    
  Source_Ebenen_Um_Kanal_wert = constrain(Source_Ebenen_Um_Kanal_wert / 33, 0, 2);     // Wert 0-2
  //Source_Ebenen_Kanal_wert = ((Source_Ebenen_Kanal_wert * 10) / 125);   // Wert 0-8

  if (Source_Ebenen_Kanal_wert < 6)  // Wert 0
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 0;
  }
  else if (Source_Ebenen_Kanal_wert < 19)  // Wert 1
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 1;
  }
  else if (Source_Ebenen_Kanal_wert < 31)  // Wert 2
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 2;
  }
  else if (Source_Ebenen_Kanal_wert < 44)  // Wert 3
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 3;
  }
  else if (Source_Ebenen_Kanal_wert < 56)  // Wert 4
  {
    ebenenkanal_Data = 99;
  }
  else if (Source_Ebenen_Kanal_wert < 69)  // Wert 5
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 4;
  }
  else if (Source_Ebenen_Kanal_wert < 81)  // Wert 6
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 5;
  }
  else if (Source_Ebenen_Kanal_wert < 94)  // Wert 7
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 6;
  }
  else if (Source_Ebenen_Kanal_wert < 106)  // Wert 8
  {
    ebenenkanal_Data = (Source_Ebenen_Um_Kanal_wert * 8) + 7;
  }
      // Serial.print(" Ebenen UM Wert: ");
      // Serial.print(Source_Ebenen_Um_Kanal_wert);
      // Serial.print(" Ebenen Wert: ");
      // Serial.print(Source_Ebenen_Kanal_wert);
      // Serial.print(" Ebenen Data: ");
      // Serial.print(ebenenkanal_Data);
}

