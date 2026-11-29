// =====================================================================================================================
// I2S_Audio  -  WAV-Player / Mixer fuer ESP32 ueber I2S (Neufassung 2026)
// Beschreibung siehe I2S_Audio.h
// =====================================================================================================================

#include "I2S_Audio.h"
#include <cstring>

fs::FS *I2S_AudioFS = &LittleFS;                        // aktives Dateisystem, wird in setup() gewaehlt

// ---------------------------------------------------------------------------------------------------------------------
// Hilfsfunktionen
// ---------------------------------------------------------------------------------------------------------------------
static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static inline int16_t clamp16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static inline void setError(String *Error, const char *Msg)
{
    if (Error) *Error = Msg;
}

// =====================================================================================================================
// Wav_Class
// =====================================================================================================================

Wav_Class::Wav_Class(const String &Name) : FileName(Name) {}

Wav_Class::~Wav_Class()
{
    if (WavFile) WavFile.close();
}

// ---- WAV-Parser -----------------------------------------------------------------------------------------------------
bool Wav_Class::ReadWavInfo(File &f, WavInfo &Info, String *Error)
{
    uint8_t hdr[12];
    if (!f.seek(0) || f.read(hdr, 12) != 12)            { setError(Error, "Datei zu kurz fuer einen WAV-Header"); return false; }
    if (memcmp(hdr, "RIFF", 4) != 0)                    { setError(Error, "Keine RIFF-Datei"); return false; }
    if (memcmp(hdr + 8, "WAVE", 4) != 0)                { setError(Error, "Keine WAVE-Datei"); return false; }

    const uint32_t fileSize = f.size();
    bool     haveFmt   = false;
    uint16_t formatTag = 0;
    uint32_t pos       = 12;

    for (int guard = 0; guard < 64; guard++)            // max. 64 Chunks durchsuchen
    {
        uint8_t ch[8];
        if (pos + 8 > fileSize || !f.seek(pos) || f.read(ch, 8) != 8) break;
        const uint32_t size = rd32(ch + 4);
        pos += 8;

        if (memcmp(ch, "fmt ", 4) == 0)
        {
            uint8_t fmt[40] = {0};
            const uint32_t n = size < sizeof(fmt) ? size : sizeof(fmt);
            if (size < 16 || f.read(fmt, n) != (int)n) { setError(Error, "fmt-Chunk defekt"); return false; }
            formatTag          = rd16(fmt + 0);
            Info.NumChannels   = rd16(fmt + 2);
            Info.SampleRate    = rd32(fmt + 4);
            Info.BitsPerSample = rd16(fmt + 14);
            if (formatTag == 0xFFFE && n >= 26)          // WAVE_FORMAT_EXTENSIBLE: SubFormat-GUID beginnt bei Offset 24
                formatTag = rd16(fmt + 24);
            haveFmt = true;
        }
        else if (memcmp(ch, "data", 4) == 0)
        {
            if (!haveFmt)                               { setError(Error, "data-Chunk vor fmt-Chunk"); return false; }
            Info.DataStart = pos;
            uint32_t avail = fileSize > pos ? fileSize - pos : 0;
            Info.DataSize  = size < avail ? size : avail; // abgeschnittene / Streaming-Dateien tolerieren

            if (formatTag != 1)                                             { setError(Error, "Nur unkomprimiertes PCM wird unterstuetzt"); return false; }
            if (Info.NumChannels != 1 && Info.NumChannels != 2)             { setError(Error, "Nur mono oder stereo"); return false; }
            if (Info.BitsPerSample != 8 && Info.BitsPerSample != 16)        { setError(Error, "Nur 8 oder 16 Bit"); return false; }
            if (Info.SampleRate == 0 || Info.SampleRate > MAX_WAV_SAMPLE_RATE) { setError(Error, "Samplerate max. 48000 Hz"); return false; }
            const uint32_t frame = Info.NumChannels * (Info.BitsPerSample / 8);
            if (Info.DataSize < frame)                                      { setError(Error, "Keine Audiodaten"); return false; }
            return true;
        }

        pos += size + (size & 1);                       // Chunks sind auf 2 Byte ausgerichtet
    }

    setError(Error, haveFmt ? "Kein data-Chunk gefunden" : "Kein fmt-Chunk gefunden");
    return false;
}

bool Wav_Class::ValidWavData(WavHeader_Struct *Wav)
{
    if (memcmp(Wav->RIFFSectionID, "RIFF", 4) != 0)           return false;
    if (memcmp(Wav->RiffFormat, "WAVE", 4) != 0)              return false;
    if (memcmp(Wav->FormatSectionID, "fmt", 3) != 0)          return false;
    if (memcmp(Wav->DataSectionID, "data", 4) != 0)           return false;
    if (Wav->FormatID != 1 || Wav->FormatSize != 16)          return false;
    if (Wav->NumChannels != 1 && Wav->NumChannels != 2)       return false;
    if (Wav->BitsPerSample != 8 && Wav->BitsPerSample != 16)  return false;
    if (Wav->SampleRate == 0 || Wav->SampleRate > MAX_WAV_SAMPLE_RATE) return false;
    return true;
}

// ---- Laden / Entladen -----------------------------------------------------------------------------------------------
bool Wav_Class::LoadWavFile()
{
    if (Playing) return FileOK;                         // Datei wird gerade vom Audio-Task benutzt

    UnLoadWavFile();
    FileOK = false;
    if (FileName.length() == 0) return false;

    WavFile = I2S_AUDIO_FS.open(FileName, FILE_READ);
    if (!WavFile)
    {
        I2S_PRINT("WAV: kann nicht oeffnen: ");
        I2S_PRINTLN(FileName);
        return false;
    }

    WavInfo info;
    String err;
    if (!ReadWavInfo(WavFile, info, &err))
    {
        I2S_PRINT("WAV: ");
        I2S_PRINT(err);
        I2S_PRINT(" - ");
        I2S_PRINTLN(FileName);
        WavFile.close();
        return false;
    }

    SampleRate    = info.SampleRate;
    NumChannels   = info.NumChannels;
    BitsPerSample = info.BitsPerSample;
    BytesPerFrame = NumChannels * (BitsPerSample / 8);
    DataStart     = info.DataStart;
    DataSize      = info.DataSize - (info.DataSize % BytesPerFrame);
    BaseStep      = (uint32_t)(((uint64_t)SampleRate << 16) / SAMPLES_PER_SEC);
    PlayingTime   = (uint32_t)((uint64_t)DataSize * 1000 / ((uint32_t)SampleRate * BytesPerFrame));

    if (DumpData)
    {
        Serial.printf("WAV %s: %u Hz, %u Kanal, %u Bit, %u Byte, %u ms\n", FileName.c_str(),
                      (unsigned)SampleRate, (unsigned)NumChannels, (unsigned)BitsPerSample,
                      (unsigned)DataSize, (unsigned)PlayingTime);
    }

    Speed    = 1.0f;
    Volume   = 100;
    Finished = true;
    FileOK   = true;
    return true;
}

void Wav_Class::UnLoadWavFile()
{
    if (Playing) return;                                // nicht unter dem Audio-Task wegziehen
    if (WavFile) WavFile.close();
}

// ---- Wiedergabe (Audio-Task) ----------------------------------------------------------------------------------------
bool Wav_Class::Refill()
{
    BufPos = 0;
    BufLen = 0;
    if (BytesLeft == 0) return false;

    uint32_t n = BytesLeft < sizeof(Buffer) ? BytesLeft : sizeof(Buffer);
    int r = WavFile.read(Buffer, n);
    if (r <= 0)
    {
        BytesLeft = 0;                                  // Lesefehler -> Ende
        return false;
    }
    BytesLeft -= (uint32_t)r;
    BufLen = (uint32_t)r - ((uint32_t)r % BytesPerFrame);
    return BufLen > 0;
}

bool Wav_Class::ReadFrame(int16_t &Left, int16_t &Right)
{
    if (BufPos + BytesPerFrame > BufLen && !Refill()) return false;

    const uint8_t *p = Buffer + BufPos;
    BufPos += BytesPerFrame;

    if (BitsPerSample == 8)                             // 8 Bit WAV ist vorzeichenlos
    {
        Left  = (int16_t)(((int16_t)p[0] - 128) << 8);
        Right = (NumChannels == 2) ? (int16_t)(((int16_t)p[1] - 128) << 8) : Left;
    }
    else
    {
        Left  = (int16_t)rd16(p);
        Right = (NumChannels == 2) ? (int16_t)rd16(p + 2) : Left;
    }
    return true;
}

bool Wav_Class::Start()
{
    Finished = true;
    if (!FileOK || !WavFile) return false;
    if (!WavFile.seek(DataStart)) return false;

    BytesLeft = DataSize;
    BufLen = BufPos = 0;
    Phase = 0;

    if (!ReadFrame(L0, R0)) return false;
    HaveNext = ReadFrame(L1, R1);
    if (!HaveNext) { L1 = L0; R1 = R0; }
    Finished = false;
    return true;
}

bool Wav_Class::Advance()
{
    if (!HaveNext) return false;
    L0 = L1;
    R0 = R1;
    HaveNext = ReadFrame(L1, R1);
    if (!HaveNext) { L1 = L0; R1 = R0; }
    return true;
}

bool Wav_Class::NextSample(int16_t &Left, int16_t &Right)
{
    if (Finished) return false;

    // lineare Interpolation zwischen aktuellem und naechstem Frame
    const int32_t frac = (int32_t)(Phase >> 1);         // Q15
    Left  = (int16_t)(L0 + (((int32_t)(L1 - L0) * frac) >> 15));
    Right = (int16_t)(R0 + (((int32_t)(R1 - R0) * frac) >> 15));

    float s = Speed;
    if (s < 0.0f) s = -s;
    if (s > 16.0f) s = 16.0f;
    Phase += (uint32_t)((float)BaseStep * s);

    while (Phase >= 0x10000u)
    {
        Phase -= 0x10000u;
        if (!Advance())
        {
            Finished = true;                            // dieser Sample wird noch ausgegeben, der naechste Aufruf meldet Ende
            break;
        }
    }
    return true;
}

// =====================================================================================================================
// I2S_Class
// =====================================================================================================================

I2S_Class::I2S_Class(uint8_t LRCLK, uint8_t BCLK, uint8_t DOUT, i2s_port_t PortNum)
    : LRCLKPin(LRCLK), BCLKPin(BCLK), DataOutPin(DOUT), Port(PortNum)
{
    // Keine Hardware im (globalen) Konstruktor anfassen - das passiert in begin()
}

I2S_Class::~I2S_Class()
{
    end();
}

bool I2S_Class::begin()
{
    if (Started) return true;

    if (Lock == nullptr) Lock = xSemaphoreCreateMutex();
    if (Lock == nullptr) return false;

#if I2S_AUDIO_NEW_DRIVER
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(Port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = I2S_AUDIO_DMA_BUF_COUNT;
    chan_cfg.dma_frame_num = I2S_AUDIO_DMA_BUF_LEN;
    chan_cfg.auto_clear    = true;                      // bei Unterlauf Stille statt Wiederholung
    if (i2s_new_channel(&chan_cfg, &TxHandle, nullptr) != ESP_OK)
    {
        I2S_PRINTLN("I2S: i2s_new_channel fehlgeschlagen");
        return false;
    }

    i2s_std_clk_config_t  clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLES_PER_SEC);
    i2s_std_slot_config_t slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    i2s_std_config_t std_cfg;
    memset(&std_cfg, 0, sizeof(std_cfg));
    std_cfg.clk_cfg       = clk_cfg;
    std_cfg.slot_cfg      = slot_cfg;
    std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.bclk = (gpio_num_t)BCLKPin;
    std_cfg.gpio_cfg.ws   = (gpio_num_t)LRCLKPin;
    std_cfg.gpio_cfg.dout = (gpio_num_t)DataOutPin;
    std_cfg.gpio_cfg.din  = I2S_GPIO_UNUSED;

    if (i2s_channel_init_std_mode(TxHandle, &std_cfg) != ESP_OK || i2s_channel_enable(TxHandle) != ESP_OK)
    {
        I2S_PRINTLN("I2S: Initialisierung fehlgeschlagen");
        i2s_del_channel(TxHandle);
        TxHandle = nullptr;
        return false;
    }
#else
    i2s_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    cfg.sample_rate          = SAMPLES_PER_SEC;
    cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count        = I2S_AUDIO_DMA_BUF_COUNT;
    cfg.dma_buf_len          = I2S_AUDIO_DMA_BUF_LEN;
    cfg.use_apll             = false;
    cfg.tx_desc_auto_clear   = true;                    // bei Unterlauf Stille statt Wiederholung
    cfg.fixed_mclk           = 0;

    i2s_pin_config_t pins;
    memset(&pins, 0, sizeof(pins));
    pins.mck_io_num   = I2S_PIN_NO_CHANGE;              // wichtig: sonst landet MCLK auf GPIO0!
    pins.bck_io_num   = BCLKPin;
    pins.ws_io_num    = LRCLKPin;
    pins.data_out_num = DataOutPin;
    pins.data_in_num  = I2S_PIN_NO_CHANGE;

    if (i2s_driver_install(Port, &cfg, 0, nullptr) != ESP_OK)
    {
        I2S_PRINTLN("I2S: i2s_driver_install fehlgeschlagen");
        return false;
    }
    if (i2s_set_pin(Port, &pins) != ESP_OK)
    {
        I2S_PRINTLN("I2S: i2s_set_pin fehlgeschlagen");
        i2s_driver_uninstall(Port);
        return false;
    }
    i2s_zero_dma_buffer(Port);
#endif

    Running = true;
    if (xTaskCreatePinnedToCore(TaskEntry, "I2S_Audio", I2S_AUDIO_TASK_STACK, this, I2S_AUDIO_TASK_PRIO,
                                &TaskHandle, I2S_AUDIO_TASK_CORE) != pdPASS)
    {
        I2S_PRINTLN("I2S: Audio-Task konnte nicht gestartet werden");
        Running = false;
        TaskHandle = nullptr;
#if I2S_AUDIO_NEW_DRIVER
        i2s_channel_disable(TxHandle);
        i2s_del_channel(TxHandle);
        TxHandle = nullptr;
#else
        i2s_driver_uninstall(Port);
#endif
        return false;
    }

    Started = true;
    return true;
}

void I2S_Class::end()
{
    if (!Started) return;

    Running = false;                                    // Task beendet sich nach dem aktuellen Block
    for (int i = 0; i < 100 && TaskHandle != nullptr; i++) vTaskDelay(pdMS_TO_TICKS(5));
    if (TaskHandle != nullptr) { vTaskDelete(TaskHandle); TaskHandle = nullptr; }

    xSemaphoreTake(Lock, portMAX_DELAY);
    while (FirstItem) Remove(FirstItem);
    xSemaphoreGive(Lock);

#if I2S_AUDIO_NEW_DRIVER
    i2s_channel_disable(TxHandle);
    i2s_del_channel(TxHandle);
    TxHandle = nullptr;
#else
    i2s_driver_uninstall(Port);
#endif
    Started = false;
}

// ---- Playlist -------------------------------------------------------------------------------------------------------
void I2S_Class::Remove(PlayListItem_Class *Item)
{
    PlayListItem_Class **pp = &FirstItem;
    while (*pp && *pp != Item) pp = &(*pp)->NextItem;
    if (*pp) *pp = Item->NextItem;

    Item->NextItem      = nullptr;
    Item->InList        = false;
    Item->StopRequested = false;
    Item->Playing       = false;
}

void I2S_Class::RequestStop(PlayListItem_Class *Item, bool Fade)
{
    if (!Item->InList) { Item->Playing = false; return; }
    if (!Fade || Item->NeedStart) { Remove(Item); return; }   // noch nicht gestartet -> sofort raus
    if (!Item->StopRequested)                                // wiederholtes Stop() verlaengert das Ausblenden nicht
    {
        Item->StopRequested = true;
        Item->FadeLeft      = FADE_SAMPLES;
    }
}

void I2S_Class::Play(PlayListItem_Class *Sound, bool Mix, int16_t TheVolume)
{
    if (Sound == nullptr || !begin()) return;

    xSemaphoreTake(Lock, portMAX_DELAY);

    if (!Mix)
    {
        for (PlayListItem_Class *it = FirstItem; it != nullptr;)
        {
            PlayListItem_Class *next = it->NextItem;
            if (it != Sound) RequestStop(it, true);
            it = next;
        }
    }

    if (TheVolume >= 0) Sound->Volume = TheVolume;
    Sound->RepeatLeft    = Sound->Repeat;
    Sound->StopRequested = false;
    Sound->NeedStart     = true;                        // Start() erfolgt im Audio-Task (Dateizugriff nur dort)

    if (!Sound->InList)                                 // hinten anhaengen
    {
        Sound->NextItem = nullptr;
        PlayListItem_Class **pp = &FirstItem;
        while (*pp) pp = &(*pp)->NextItem;
        *pp = Sound;
        Sound->InList = true;
    }
    Sound->Playing = true;

    xSemaphoreGive(Lock);
}

void I2S_Class::Stop(PlayListItem_Class *Sound, bool Fade)
{
    if (Sound == nullptr) return;
    if (!Started) { Sound->Playing = false; return; }
    xSemaphoreTake(Lock, portMAX_DELAY);
    RequestStop(Sound, Fade);
    xSemaphoreGive(Lock);
}

void I2S_Class::StopAllSounds(bool Fade)
{
    if (!Started) return;
    xSemaphoreTake(Lock, portMAX_DELAY);
    for (PlayListItem_Class *it = FirstItem; it != nullptr;)
    {
        PlayListItem_Class *next = it->NextItem;
        RequestStop(it, Fade);
        it = next;
    }
    xSemaphoreGive(Lock);
}

bool I2S_Class::AlreadyPlaying(PlayListItem_Class *Item)
{
    return Item != nullptr && Item->InList;
}

// ---- Audio-Task -----------------------------------------------------------------------------------------------------
void I2S_Class::TaskEntry(void *Arg)
{
    static_cast<I2S_Class *>(Arg)->TaskLoop();
}

void I2S_Class::TaskLoop()
{
    while (Running)
    {
        xSemaphoreTake(Lock, portMAX_DELAY);
        MixBlock();
        xSemaphoreGive(Lock);

        // blockiert, bis im DMA-Puffer Platz ist -> gibt den Takt vor
        size_t written = 0;
#if I2S_AUDIO_NEW_DRIVER
        i2s_channel_write(TxHandle, OutBuf, sizeof(OutBuf), &written, portMAX_DELAY);
#else
        i2s_write(Port, OutBuf, sizeof(OutBuf), &written, portMAX_DELAY);
#endif
    }
    TaskHandle = nullptr;
    vTaskDelete(nullptr);
}

void I2S_Class::MixBlock()
{
    memset(MixL, 0, sizeof(MixL));
    memset(MixR, 0, sizeof(MixR));

    for (PlayListItem_Class *it = FirstItem; it != nullptr;)
    {
        PlayListItem_Class *next = it->NextItem;    // vor einem evtl. Remove() merken

        if (it->NeedStart)
        {
            it->NeedStart = false;
            if (!it->Start()) { Remove(it); it = next; continue; }
        }

        int32_t vol = it->Volume;
        if (vol < 0) vol = 0;
        if (vol > 400) vol = 400;
        const int32_t gain = (vol * 256) / 100;         // Q8

        for (int i = 0; i < I2S_AUDIO_MIX_FRAMES; i++)
        {
            int32_t g = gain;
            if (it->StopRequested)
            {
                if (it->FadeLeft == 0) { Remove(it); break; }
                g = (gain * it->FadeLeft) / FADE_SAMPLES;
                it->FadeLeft--;
            }

            int16_t l, r;
            if (!it->NextSample(l, r))
            {
                bool again = false;
                if (!it->StopRequested && (it->RepeatForever || it->RepeatLeft > 0))
                {
                    if (!it->RepeatForever) it->RepeatLeft--;
                    again = it->Start() && it->NextSample(l, r);   // nahtlos weiter
                }
                if (!again) { Remove(it); break; }
            }

            MixL[i] += ((int32_t)l * g) >> 8;
            MixR[i] += ((int32_t)r * g) >> 8;
        }
        it = next;
    }

    // Master-Lautstaerke + Limiter (sofortiges Absenken, langsames Erholen) gegen Uebersteuern beim Mischen
    int32_t mv = Volume;
    if (mv < 0) mv = 0;
    if (mv > 400) mv = 400;
    const int32_t master = (mv * 256) / 100;

    for (int i = 0; i < I2S_AUDIO_MIX_FRAMES; i++)
    {
        int32_t l = (MixL[i] * master) >> 8;
        int32_t r = (MixR[i] * master) >> 8;

        int32_t peak = abs(l) > abs(r) ? abs(l) : abs(r);
        float target = peak > 32767 ? 32767.0f / (float)peak : 1.0f;
        if (target < LimiterGain) LimiterGain = target;
        else                      LimiterGain += (target - LimiterGain) * 0.0005f;

        if (LimiterGain < 0.9999f)
        {
            l = (int32_t)((float)l * LimiterGain);
            r = (int32_t)((float)r * LimiterGain);
        }

#if I2S_AUDIO_SWAP_LR
        OutBuf[2 * i]     = clamp16(r);
        OutBuf[2 * i + 1] = clamp16(l);
#else
        OutBuf[2 * i]     = clamp16(l);
        OutBuf[2 * i + 1] = clamp16(r);
#endif
    }
}
