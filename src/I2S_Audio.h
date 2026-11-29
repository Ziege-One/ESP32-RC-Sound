// =====================================================================================================================
// I2S_Audio  -  WAV-Player / Mixer fuer ESP32 ueber I2S (Neufassung 2026)
//
// Urspruenglich basierend auf der XTronical I2S Audio Library (c) XTronical 2018-2021, GNU GPL 3.0
// Komplett neu geschrieben fuer ESP32-RC-Sound:
//   - eigener Audio-Task: mischt und schreibt direkt per DMA, loop() wird nicht mehr blockiert
//   - Playlist durch Mutex geschuetzt (Play/Stop aus loop(), Mischen im Audio-Task)
//   - Resampling mit Festkomma-Phasenakkumulator + linearer Interpolation (sauberer Klang bei Speed != 1)
//   - nahtloses Wiederholen (RepeatForever / Repeat) ohne Knacken am Loop-Punkt
//   - kurzes Ausblenden bei Stop() gegen Knackser
//   - WAV-Parser wertet Chunks aus (LIST/fact/... werden uebersprungen, fmt > 16 Byte, WAVE_FORMAT_EXTENSIBLE)
//   - funktioniert mit Arduino-Core 2.x (Legacy-Treiber driver/i2s.h) und 3.x (neuer Treiber driver/i2s_std.h)
//
//   - Dateisystem zur Laufzeit waehlbar: SD-Karte oder LittleFS (I2S_AudioFS)
//   - laeuft auf Dual-Core (ESP32) und Single-Core (ESP32-C3) Chips
//
// Unterstuetzt: PCM, 8 Bit (unsigned) / 16 Bit (signed), mono / stereo, 1..48000 Hz
// Ausgabe:      16 Bit stereo, SAMPLES_PER_SEC
// =====================================================================================================================
#pragma once

#include <Arduino.h>

// Dateisystem fuer die WAV-Dateien - wird zur Laufzeit gewaehlt:
// SD-Karte, wenn eine gesteckt ist, sonst LittleFS (interner Flash). Umschalten mit I2S_AudioFS = &SD / &LittleFS
// (nur solange keine WAV-Datei geoeffnet ist).
#include <FS.h>
#include <SD.h>
#include <LittleFS.h>
extern fs::FS *I2S_AudioFS;             // aktives Dateisystem (Standard: LittleFS)
#define I2S_AUDIO_FS (*I2S_AudioFS)

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_idf_version.h"

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  #include "driver/i2s_std.h"
  #define I2S_AUDIO_NEW_DRIVER 1
#else
  #include "driver/i2s.h"
  #define I2S_AUDIO_NEW_DRIVER 0
#endif

// ---------------------------------------------------------------------------------------------------------------------
// Einstellungen (koennen vor dem Include bzw. per build_flags ueberschrieben werden)
// ---------------------------------------------------------------------------------------------------------------------
#ifndef SAMPLES_PER_SEC
#define SAMPLES_PER_SEC 44100        // Ausgabe-Samplerate
#endif
#ifndef I2S_AUDIO_DMA_BUF_COUNT
#define I2S_AUDIO_DMA_BUF_COUNT 10      // Anzahl DMA-Puffer
#endif
#ifndef I2S_AUDIO_DMA_BUF_LEN
#define I2S_AUDIO_DMA_BUF_LEN 256       // Frames pro DMA-Puffer  (10 x 256 Frames = ca. 58 ms Puffer)
#endif
#ifndef I2S_AUDIO_MIX_FRAMES
#define I2S_AUDIO_MIX_FRAMES 256        // Frames, die pro Durchlauf gemischt werden
#endif
#ifndef WAV_READ_BYTES
#define WAV_READ_BYTES 2048       // Lesepuffer je Sound (Vielfaches von 4!)
#endif
#ifndef FADE_SAMPLES
#define FADE_SAMPLES 256          // Ausblendlaenge bei Stop() (ca. 6 ms)
#endif
#ifndef I2S_AUDIO_TASK_PRIO
#define I2S_AUDIO_TASK_PRIO 5           // ueber loop() (1), unter WiFi
#endif
#ifndef I2S_AUDIO_TASK_CORE
  #if CONFIG_FREERTOS_UNICORE
    #define I2S_AUDIO_TASK_CORE 0       // Single-Core (ESP32-C3)
  #else
    #define I2S_AUDIO_TASK_CORE 1       // Dual-Core: neben loop(), getrennt von WiFi (Core 0)
  #endif
#endif
#ifndef I2S_AUDIO_DEBUG
#define I2S_AUDIO_DEBUG 0               // 1 = Meldungen auf Serial (USB-CDC kann ohne Monitor blockieren)
#endif
#if I2S_AUDIO_DEBUG
  #define I2S_PRINT(...)   Serial.print(__VA_ARGS__)
  #define I2S_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
  #define I2S_PRINT(...)   ((void)0)
  #define I2S_PRINTLN(...) ((void)0)
#endif
#ifndef I2S_AUDIO_TASK_STACK
#define I2S_AUDIO_TASK_STACK 6144
#endif
#ifndef I2S_AUDIO_SWAP_LR
#define I2S_AUDIO_SWAP_LR 1             // L/R-Reihenfolge im Speicher (wie bisher XT-Lib: R zuerst). Bei vertauschten Kanaelen auf 0 setzen.
#endif
#ifndef MAX_WAV_SAMPLE_RATE
#define MAX_WAV_SAMPLE_RATE 48000
#endif

#define DEFAULT_MASTER_VOLUME 100    // Master-Lautstaerke in %

static_assert(WAV_READ_BYTES % 4 == 0, "WAV_READ_BYTES muss ein Vielfaches von 4 sein");

// ---------------------------------------------------------------------------------------------------------------------
// Klassischer 44-Byte-WAV-Header (nur noch fuer Kompatibilitaet / ValidWavData)
// ---------------------------------------------------------------------------------------------------------------------
struct WavHeader_Struct
{
    char     RIFFSectionID[4];   // "RIFF"
    uint32_t Size;               // Dateigroesse - 8
    char     RiffFormat[4];      // "WAVE"
    char     FormatSectionID[4]; // "fmt "
    uint32_t FormatSize;         // 16
    uint16_t FormatID;           // 1 = PCM
    uint16_t NumChannels;        // 1 = mono, 2 = stereo
    uint32_t SampleRate;
    uint32_t ByteRate;
    uint16_t BlockAlign;
    uint16_t BitsPerSample;
    char     DataSectionID[4];   // "data"
    uint32_t DataSize;
};

// Ergebnis des WAV-Parsers
struct WavInfo
{
    uint32_t SampleRate    = 0;
    uint16_t NumChannels   = 0;
    uint16_t BitsPerSample = 0;
    uint32_t DataStart     = 0;  // Byte-Offset der Audiodaten in der Datei
    uint32_t DataSize      = 0;  // Laenge der Audiodaten in Byte
};

class I2S_Class;

// ---------------------------------------------------------------------------------------------------------------------
// Basisklasse fuer alles, was abgespielt werden kann
// ---------------------------------------------------------------------------------------------------------------------
class PlayListItem_Class
{
    friend class I2S_Class;

public:
    virtual ~PlayListItem_Class() {}

    volatile bool    Playing       = false; // true solange der Sound in der Playlist ist (auch waehrend des Ausblendens)
    volatile int16_t Volume        = 100;   // Lautstaerke in %, 0..400
    volatile bool    RepeatForever = false; // endlos wiederholen (nahtlos)
    uint16_t         Repeat        = 0;     // Anzahl zusaetzlicher Wiederholungen (wenn nicht RepeatForever)
    bool             DumpData      = false; // Debug-Ausgaben

protected:
    // Werden ausschliesslich im Audio-Task aufgerufen
    virtual bool Start() { return false; }                          // an den Anfang setzen, false = nicht abspielbar
    virtual bool NextSample(int16_t &Left, int16_t &Right) { return false; } // false = Ende erreicht

private:
    PlayListItem_Class *NextItem = nullptr;
    bool     InList        = false;
    bool     NeedStart     = false;
    bool     StopRequested = false;
    uint16_t FadeLeft      = 0;
    uint16_t RepeatLeft    = 0;
};

// ---------------------------------------------------------------------------------------------------------------------
// WAV-Datei aus dem Dateisystem (I2S_AUDIO_FS)
// ---------------------------------------------------------------------------------------------------------------------
class Wav_Class : public PlayListItem_Class
{
public:
    explicit Wav_Class(const String &FileName);
    ~Wav_Class() override;

    String         FileName;            // Pfad im Dateisystem, z. B. "/motor.wav"
    bool           FileOK = false;      // true = Datei geoeffnet und gueltig
    volatile float Speed  = 1.0f;       // Abspielgeschwindigkeit: 1 = normal, 0.5 = halb, 2 = doppelt (0..16)

    // Infos der geladenen Datei
    uint32_t SampleRate    = 0;
    uint16_t NumChannels   = 0;
    uint16_t BitsPerSample = 0;
    uint32_t DataSize      = 0;
    uint32_t PlayingTime   = 0;         // Laenge in ms (bei Speed 1)

    bool LoadWavFile();                 // Datei oeffnen + Header pruefen, setzt FileOK. Nicht waehrend Playing!
    void UnLoadWavFile();               // Datei schliessen (nur wenn nicht Playing)

    // WAV-Header einer geoeffneten Datei auswerten (Chunks werden durchsucht).
    // Error erhaelt bei Fehler eine lesbare Meldung.
    static bool ReadWavInfo(File &f, WavInfo &Info, String *Error = nullptr);
    // Alte Pruefung des starren 44-Byte-Headers (Kompatibilitaet)
    static bool ValidWavData(WavHeader_Struct *Wav);

protected:
    bool Start() override;
    bool NextSample(int16_t &Left, int16_t &Right) override;

private:
    bool ReadFrame(int16_t &Left, int16_t &Right);
    bool Refill();
    bool Advance();

    File     WavFile;
    uint32_t DataStart     = 0;
    uint8_t  BytesPerFrame = 0;
    uint32_t BaseStep      = 0;         // Q16.16: SampleRate / SAMPLES_PER_SEC

    uint8_t  Buffer[WAV_READ_BYTES];
    uint32_t BufLen    = 0;
    uint32_t BufPos    = 0;
    uint32_t BytesLeft = 0;             // noch nicht gelesene Datenbytes

    int16_t  L0 = 0, R0 = 0;            // aktueller Frame
    int16_t  L1 = 0, R1 = 0;            // naechster Frame (fuer Interpolation)
    bool     HaveNext = false;
    bool     Finished = true;
    uint32_t Phase    = 0;              // Q16 Bruchteil zwischen Frame 0 und 1
};

// ---------------------------------------------------------------------------------------------------------------------
// I2S-Ausgabe + Mixer
// ---------------------------------------------------------------------------------------------------------------------
class I2S_Class
{
public:
    I2S_Class(uint8_t LRCLKPin, uint8_t BCLKPin, uint8_t DataOutPin, i2s_port_t Port = I2S_NUM_0);
    ~I2S_Class();

    bool begin();   // Treiber + Audio-Task starten (wird bei Bedarf automatisch aufgerufen)
    void end();     // alles stoppen und Treiber freigeben

    void FillBuffer() { begin(); }  // Kompatibilitaet: das Mischen erledigt jetzt der Audio-Task

    void Play(PlayListItem_Class *Sound, bool Mix = true, int16_t TheVolume = -1);
    void Stop(PlayListItem_Class *Sound, bool Fade = true);
    void StopAllSounds(bool Fade = true);
    bool AlreadyPlaying(PlayListItem_Class *Item);

    volatile int16_t Volume = DEFAULT_MASTER_VOLUME; // Master-Lautstaerke in %

private:
    static void TaskEntry(void *Arg);
    void TaskLoop();
    void MixBlock();
    void Remove(PlayListItem_Class *Item);          // nur mit gehaltenem Lock aufrufen
    void RequestStop(PlayListItem_Class *Item, bool Fade);

    uint8_t    LRCLKPin, BCLKPin, DataOutPin;
    i2s_port_t Port;
#if I2S_AUDIO_NEW_DRIVER
    i2s_chan_handle_t TxHandle = nullptr;
#endif

    SemaphoreHandle_t      Lock       = nullptr;
    TaskHandle_t           TaskHandle = nullptr;
    volatile bool          Running    = false;
    bool                   Started    = false;
    PlayListItem_Class *FirstItem  = nullptr;

    float   LimiterGain = 1.0f;
    int32_t MixL[I2S_AUDIO_MIX_FRAMES];
    int32_t MixR[I2S_AUDIO_MIX_FRAMES];
    int16_t OutBuf[I2S_AUDIO_MIX_FRAMES * 2];
};
