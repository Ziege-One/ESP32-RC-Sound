#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <SD.h>
#include <LittleFS.h>
#include <vector>
#include <algorithm>
#include "esp_wifi.h"

#include "WebServerManager.h"
#include "config.h"
#include "I2S_Audio.h"

// ---- aus ESP32-RC-Sound.ino ----------------------------------------------
extern bool Sound_on_web[9];
extern uint16_t channel_output[16];
extern volatile unsigned int PWM_pulse_width[6];
extern uint16_t einkanal_Data;
extern uint16_t ebenenkanal_Data;
extern bool BUS_OK;
extern char versionString[6];
extern volatile bool reloadSounds;
extern bool sdCardActive;                   // true = SD-Karte, false = LittleFS
bool releaseSoundFiles();                  // schliesst alle WAVs, false = es spielt etwas

bool WebServerManager::running = false;

static WebServer server(80);

// ==========================================================================
// HILFSFUNKTIONEN
// ==========================================================================
static const char TMP_UPLOAD[] = "/_upload.tmp";

static String jesc(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

static void jarr(String& j, const char* key, const int* a, int n) {
  j += '"'; j += key; j += "\":[";
  for (int i = 0; i < n; i++) { if (i) j += ','; j += String(a[i]); }
  j += "],";
}

// Dateiname bereinigen: nur Name (kein Pfad), nur sichere Zeichen
static String cleanName(String n) {
  n.replace("\\", "/");
  int p = n.lastIndexOf('/');
  if (p >= 0) n = n.substring(p + 1);
  String o;
  for (size_t i = 0; i < n.length(); i++) {
    char c = n[i];
    if (isalnum((unsigned char)c) || c == '.' || c == '-' || c == '_' || c == ' ' || c == '(' || c == ')') o += c;
    else o += '_';
  }
  return o;
}

static bool isWavName(const String& n) {
  String l = n; l.toLowerCase();
  return l.endsWith(".wav") && !l.startsWith("._");
}

// Name aus Request pruefen: "/name.wav", kein weiterer Pfad
static bool validPath(const String& p) {
  if (p.length() < 2 || p.length() >= FILE_NAME_LEN) return false;
  if (p[0] != '/') return false;
  if (p.indexOf('/', 1) >= 0 || p.indexOf("..") >= 0) return false;
  return true;
}

static String pathArg() {
  String n = server.arg("name");
  if (!n.startsWith("/")) n = "/" + n;
  return n;
}

typedef std::vector<std::pair<String, uint32_t>> FileList;

static void collectWavs(FileList& v) {
  File root = I2S_AUDIO_FS.open("/");
  if (!root) return;
  File f = root.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      String n = f.name();
      int p = n.lastIndexOf('/');
      if (p >= 0) n = n.substring(p + 1);
      if (isWavName(n)) v.push_back({ "/" + n, (uint32_t)f.size() });
    }
    f = root.openNextFile();
  }
  root.close();
  std::sort(v.begin(), v.end(), [](const std::pair<String, uint32_t>& a, const std::pair<String, uint32_t>& b) {
    String x = a.first, y = b.first; x.toLowerCase(); y.toLowerCase();
    return x < y;
  });
}

static String filesJson() {
  FileList v; collectWavs(v);
  String j = "[";
  for (size_t i = 0; i < v.size(); i++) {
    if (i) j += ',';
    j += "{\"n\":\""; j += jesc(v[i].first); j += "\",\"s\":"; j += String(v[i].second); j += "}";
  }
  j += "]";
  return j;
}

// Pruefen ob die WAV vom Player abgespielt werden kann (gleiche Pruefung wie Wav_Class)
static String checkWav(const char* path) {
  File f = I2S_AUDIO_FS.open(path);
  if (!f) return "Datei nicht lesbar";
  WavInfo info;
  String err;
  bool ok = Wav_Class::ReadWavInfo(f, info, &err);
  f.close();
  if (!ok)
    return "Format nicht unterstuetzt: " + err + " (PCM, 8/16 Bit, mono/stereo, max. 48 kHz)";
  return "";
}

// Bezeichnung der Funktion, der ein Dateiname zugewiesen ist (leer = nicht zugewiesen)
static String usedBy(const String& name) {
  static const char* const names[SOUND_FILE_COUNT] = {
    "Motor Start", "Motor Loop", "Motor Shutdown",
    "Sound 1", "Sound 2", "Sound 3", "Sound 4", "Sound 5", "Sound 6", "Sound 7", "Sound 8"
  };
  String r;
  for (int i = 0; i < SOUND_FILE_COUNT; i++) {
    if (name.equalsIgnoreCase(config.Sound_File[i])) {
      if (r.length()) r += ", ";
      r += names[i];
    }
  }
  return r;
}

// ==========================================================================
// KONFIGURATION (API)
// ==========================================================================
struct IntParam { const char* key; int* p; int mn; int mx; };
static const IntParam PARAMS[] = {
  { "speed",  &config.Source_Speed_Sound_0,    0, 999 },
  { "tmode",  &config.throttle_mode,           0, 1   },
  { "dmin",   &config.Min_Speed_Sound_0,       0, 200 },
  { "dmax",   &config.Max_Speed_Sound_0,       100, 600 },
  { "ekch",   &config.Einkanal_Channel,        0, 999 },
  { "ekmode", &config.Einkanal_mode,           0, 999 },
  { "eksys",  &config.Einkanal_RC_System,      0, 4   },
  { "addr",   &config.modul_adress,            0, 20  },
  { "ebum",   &config.Source_Ebenen_Um_Kanal,  0, 999 },
  { "ebch",   &config.Source_Ebenen_Kanal,     0, 999 },
  { "ramp",   &config.throttle_ramp,           0, 50  },
  { "dead",   &config.throttle_dead_band,      0, 50  },
  { "delay",  &config.shutdowndelay,           0, 60  },
  { "toggle", &config.engine_on_toggle,        0, 1   },
  { "hw",     &config.Hardware_Config,         0, 1   },
  { "pmin",   &config.PWM_scale_min,           0, 4095 },
  { "pmax",   &config.PWM_scale_max,           0, 4095 },
};

static void apiState() {
  String j; j.reserve(3000);
  j += "{\"ver\":\""; j += versionString; j += "\",";
  jarr(j, "src",  config.Source_Start_Sound, 9);
  jarr(j, "vol",  config.Volumen_Sound,      9);
  jarr(j, "mode", config.Mode_Sound,         9);

  j += "\"file\":[";
  for (int i = 0; i < SOUND_FILE_COUNT; i++) {
    if (i) j += ',';
    j += '"'; j += jesc(config.Sound_File[i]); j += '"';
  }
  j += "],";

  for (size_t i = 0; i < sizeof(PARAMS) / sizeof(PARAMS[0]); i++) {
    j += '"'; j += PARAMS[i].key; j += "\":"; j += String(*PARAMS[i].p); j += ',';
  }
  j += "\"files\":"; j += filesJson();
  j += "}";
  server.send(200, "application/json", j);
}

static void apiSet() {
  String k = server.arg("k");
  int    i = server.arg("i").toInt();
  String v = server.arg("v");
  int    n = v.toInt();
  bool  ok = true;

  if      (k == "src"  && i >= 0 && i < 9) config.Source_Start_Sound[i] = constrain(n, 0, 999);
  else if (k == "vol"  && i >= 0 && i < 9) config.Volumen_Sound[i]      = constrain(n, 0, 200);
  else if (k == "mode" && i >= 1 && i < 9) config.Mode_Sound[i]         = constrain(n, 0, 2);
  else if (k == "file" && i >= 0 && i < SOUND_FILE_COUNT) {
    if (v.length() == 0 || (validPath(v) && isWavName(v))) {
      strlcpy(config.Sound_File[i], v.c_str(), FILE_NAME_LEN);
      reloadSounds = true;                  // Zuordnung wird im loop() uebernommen
    } else ok = false;
  }
  else {
    ok = false;
    for (size_t p = 0; p < sizeof(PARAMS) / sizeof(PARAMS[0]); p++) {
      if (k == PARAMS[p].key) { *PARAMS[p].p = constrain(n, PARAMS[p].mn, PARAMS[p].mx); ok = true; break; }
    }
  }
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "Ungueltig");
}

static void apiPreset() {
  String n = server.arg("n");
  if      (n == "sbus")  set_sbus();
  else if (n == "pwm")   set_pwm();
  else if (n == "pin")   set_pin();
  else if (n == "reset") { Reset_all(); reloadSounds = true; }
  else { server.send(400, "text/plain", "Ungueltig"); return; }
  server.send(200, "text/plain", "OK");
}

static void apiLive() {
  String j = "{\"ch\":[";
  for (int i = 0; i < 16; i++) { if (i) j += ','; j += String(channel_output[i]); }
  j += "],\"pwm\":[";
  for (int i = 0; i < 6; i++)  { if (i) j += ','; j += String((unsigned int)PWM_pulse_width[i]); }
  j += "],\"eb\":"; j += String(ebenenkanal_Data);
  j += ",\"ek\":";  j += String(einkanal_Data);
  j += ",\"bus\":"; j += BUS_OK ? "1" : "0";
  j += "}";
  server.send(200, "application/json", j);
}

// ==========================================================================
// DATEIEN (SD-Karte oder LittleFS, siehe I2S_AUDIO_FS)
// ==========================================================================
static File   upFile;
static String upErr, upWarn;

static void handleUpload() {
  HTTPUpload& up = server.upload();

  if (up.status == UPLOAD_FILE_START) {
    upErr = ""; upWarn = "";
    String name = cleanName(up.filename);
    Serial.printf("Upload Start: %s\n", name.c_str());

    if (!isWavName(name))                       { upErr = "Nur .wav-Dateien erlaubt"; return; }
    if (name.length() + 1 >= FILE_NAME_LEN)     { upErr = "Dateiname zu lang (max. " + String(FILE_NAME_LEN - 2) + " Zeichen)"; return; }
    if (!releaseSoundFiles())                   { upErr = "Es spielt gerade ein Sound - bitte erst stoppen"; return; }

    I2S_AUDIO_FS.remove(TMP_UPLOAD);
    upFile = I2S_AUDIO_FS.open(TMP_UPLOAD, FILE_WRITE);
    if (!upFile) upErr = sdCardActive ? "SD-Karte nicht beschreibbar" : "Interner Speicher (LittleFS) nicht beschreibbar";
  }
  else if (up.status == UPLOAD_FILE_WRITE) {
    if (upFile && upErr.length() == 0) {
      if (upFile.write(up.buf, up.currentSize) != up.currentSize) upErr = sdCardActive ? "Schreibfehler (SD-Karte voll?)" : "Schreibfehler (interner Speicher voll?)";
    }
  }
  else if (up.status == UPLOAD_FILE_END) {
    if (upFile) upFile.close();
    String target = "/" + cleanName(up.filename);
    if (upErr.length() == 0) {
      upWarn = checkWav(TMP_UPLOAD);
      I2S_AUDIO_FS.remove(target.c_str());
      if (!I2S_AUDIO_FS.rename(TMP_UPLOAD, target.c_str())) upErr = "Datei konnte nicht gespeichert werden";
      else Serial.printf("Upload fertig: %s (%u Bytes)\n", target.c_str(), (unsigned)up.totalSize);
    } else {
      I2S_AUDIO_FS.remove(TMP_UPLOAD);
    }
  }
  else if (up.status == UPLOAD_FILE_ABORTED) {
    if (upFile) upFile.close();
    I2S_AUDIO_FS.remove(TMP_UPLOAD);
    upErr = "Upload abgebrochen";
  }
  yield();
}

static void uploadDone() {
  if (upErr.length()) server.send(400, "text/plain", upErr);
  else server.send(200, "text/plain", upWarn.length() ? "WARN: " + upWarn : String("OK"));
}

static void deleteFile() {
  String n = pathArg();
  if (!validPath(n)) { server.send(400, "text/plain", "Ungueltiger Name"); return; }
  String used = usedBy(n);
  if (used.length()) { server.send(409, "text/plain", "Wird noch verwendet von: " + used); return; }
  if (!I2S_AUDIO_FS.exists(n)) { server.send(404, "text/plain", "Nicht gefunden"); return; }
  server.send(I2S_AUDIO_FS.remove(n) ? 200 : 500, "text/plain", "OK");
}

static void downloadFile() {
  String n = pathArg();
  if (!validPath(n) || !I2S_AUDIO_FS.exists(n)) { server.send(404, "text/plain", "Nicht gefunden"); return; }
  File f = I2S_AUDIO_FS.open(n);
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + n.substring(1) + "\"");
  server.streamFile(f, "audio/wav");
  f.close();
}

static void apiSd() {
  // usedBytes() kann auf grossen Karten einige Sekunden dauern -> eigener Aufruf
  uint64_t total, used;
  if (sdCardActive) { total = SD.totalBytes();       used = SD.usedBytes(); }
  else              { total = LittleFS.totalBytes(); used = LittleFS.usedBytes(); }
  String j = "{\"total\":" + String((uint32_t)(total / 1024)) +
             ",\"used\":"  + String((uint32_t)(used  / 1024)) +
             ",\"fs\":\""  + (sdCardActive ? "SD-Karte" : "Interner Speicher (LittleFS)") + "\"}";
  server.send(200, "application/json", j);
}

// ==========================================================================
// SEITEN
// ==========================================================================
static const char CSS[] PROGMEM = R"HTML(
*{box-sizing:border-box}
html,body{font-family:Verdana,Helvetica,sans-serif;background:#f4f4f9;margin:0;color:#111}
body{max-width:640px;margin:16px auto;padding:10px}
.card{background:#fff;padding:16px;border-radius:12px;border:4px solid #000;box-shadow:0 4px 10px rgba(0,0,0,.1)}
h1{font-size:24px;text-align:center;margin:0 0 12px}
h2{font-size:19px;text-align:center;margin:18px 0 8px}
.nav{display:flex;gap:8px;margin-bottom:16px}
.nav a{flex:1;text-align:center;padding:10px 4px;border:3px solid #000;border-radius:8px;text-decoration:none;font-weight:bold;color:#000;background:#e0e0e0;font-size:14px}
.nav a.active{background:#4CAF50;color:#fff}
.nav a.active.red{background:#f00}
details{border:3px solid #000;border-radius:10px;margin:10px 0;padding:0 12px;background:#fafafa}
summary{font-weight:bold;font-size:18px;padding:12px 0;cursor:pointer}
.row{margin:10px 0}
.lbl{font-size:14px;font-weight:bold;margin-bottom:4px}
select,input[type=number]{width:100%;padding:10px;font-size:16px;border:3px solid #000;border-radius:8px;background:#e2e2e2}
.slider{width:100%;height:28px}
.button{border:3px solid #000;color:#fff;padding:8px 14px;border-radius:8px;font-size:15px;font-weight:bold;cursor:pointer;margin:3px}
.button1{background:#4CAF50}.button2{background:#f00}.button3{background:#e6b800;color:#000}
.btnrow{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin:10px 0}
.full{display:block;width:100%;padding:14px;font-size:20px;margin:10px 0;border-radius:10px;border-width:4px}
.file-input{display:block;width:100%;padding:10px;margin-bottom:10px;font-size:15px;border:2px dashed #888;border-radius:8px;background:#fafafa}
.file-list{list-style:none;padding:0;margin:10px 0}
.file-item{display:flex;align-items:center;justify-content:space-between;padding:10px;margin-bottom:8px;background:#f9f9f9;border:2px solid #000;border-radius:8px;word-break:break-all}
.file-name{font-size:15px;font-weight:bold;padding-right:10px}
.file-name small{display:block;font-weight:normal;color:#555}
.file-actions{display:flex;gap:5px;flex-shrink:0}
progress{width:100%;height:24px;margin-top:8px}
.small{font-size:12px;color:#555;text-align:center;margin:12px 0 0}
.center{text-align:center;font-weight:bold;margin:8px 0}
.mono{font-family:monospace;font-size:13px;line-height:1.5}
#msg{position:sticky;top:0;z-index:5;margin:0 0 10px;padding:8px;border-radius:8px;border:3px solid #000;background:#d7f5d7;text-align:center;font-weight:bold;font-size:14px;display:none}
#msg.err{background:#ffd0d0}
.warn{color:#b36b00}.bad{color:#d32f2f}.good{color:#388E3C}
)HTML";


static const char PAGE_CONFIG[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="UTF-8"><title>ESP32 RC-Sound</title>
<meta name="viewport" content="width=device-width, initial-scale=1"><link rel="icon" href="data:,">
<link rel="stylesheet" href="/s.css"></head><body>
<div class="card">
<div class="nav"><a href="/" class="active">Konfiguration</a><a href="/files">Dateien</a><a href="/firmware">Firmware</a></div>
<h1>ESP32 RC-Sound</h1>
<div id="msg"></div>
<div id="app">Lade ...</div>
<p class="small">Firmware Version: <span id="ver">...</span></p>
</div>
<script>
const $=id=>document.getElementById(id);
const pad=n=>String(n).padStart(2,'0');
const R=(a,b)=>Array.from({length:b-a+1},(_,i)=>a+i);
const esc=s=>String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
let st=null, tmr=null;

// ---- Auswahllisten --------------------------------------------------------
const OPT=[['Optionen',[[200,'Dauerbetrieb an'],[999,'Deaktiviert']]]];
const G_BASE=[
 ['BUS Kanal Low', R(0,15).map(n=>[n,'BUS Kanal Low '+pad(n+1)])],
 ['BUS Kanal High',R(0,15).map(n=>[n+20,'BUS Kanal High '+pad(n+1)])],
 ['PWM Pin Low',   R(0,5).map(n=>[n+40,'PWM Pin Low '+pad(n+1)])],
 ['PWM Pin High',  R(0,5).map(n=>[n+50,'PWM Pin High '+pad(n+1)])],
 ['Eingang Pin',   R(0,5).map(n=>[n+60,'Eingang Pin '+pad(n+1)])],
 ['Einkanal',      R(0,7).map(n=>[n+70,'Einkanal '+pad(n+1)])]];
const G_MOTOR=G_BASE.concat(OPT);
const G_SOUND=G_BASE.concat([['Ebenen Umschaltung',R(0,23).map(n=>[n+80,'Ebene '+pad(Math.floor(n/8)+1)+' Kanal '+pad(n%8+1)])]],OPT);
const G_SPEED=[['BUS Kanal',R(0,15).map(n=>[n,'BUS Kanal '+pad(n+1)])],['PWM Pin',R(0,5).map(n=>[n+20,'PWM Pin '+pad(n+1)])],['Optionen',[[999,'Deaktiviert']]]];
const G_EKCH=[['SBUS Kanal',R(0,15).map(n=>[n,'SBUS Kanal '+pad(n+1)])],['Optionen',[[999,'Deaktiviert']]]];
const MODES=[[0,'Normal'],[1,'Loop'],[2,'Tippbetrieb']];

// ---- HTML-Bausteine -------------------------------------------------------
const flat=(l,cur)=>l.map(([v,t])=>`<option value="${esc(v)}"${v==cur?' selected':''}>${esc(t)}</option>`).join('');
const grp=(g,cur)=>g.map(([l,o])=>`<optgroup label="${l}">${flat(o,cur)}</optgroup>`).join('');
const row=(lbl,inner)=>`<div class="row"><div class="lbl">${lbl}</div>${inner}</div>`;
const selF=(k,i,lbl,opts)=>row(lbl,`<select onchange="S('${k}',${i},this.value)">${opts}</select>`);
function sld(k,i,lbl,min,max,step,cur,unit){
  const id='v_'+k+'_'+i;
  return row(`${lbl}: <span id="${id}">${cur}${unit}</span>`,
   `<input type="range" class="slider" min="${min}" max="${max}" step="${step}" value="${cur}" oninput="$('${id}').textContent=this.value+'${unit}'" onchange="S('${k}',${i},this.value)">`);
}
function fileOpts(cur){
  const l=[['','— kein Sound —']].concat(st.files.map(f=>[f.n,f.n.slice(1)+' ('+Math.round(f.s/1024)+' KB)']));
  if(cur && !st.files.some(f=>f.n==cur)) l.push([cur,'⚠ '+cur.slice(1)+' (Datei fehlt)']);
  return flat(l,cur);
}
const fileSel=(i,lbl)=>selF('file',i,lbl,fileOpts(st.file[i]));

// ---- Seite aufbauen -------------------------------------------------------
function render(){
  const open=[...document.querySelectorAll('details')].map(d=>d.open);
  let h='';
  h+=`<details open><summary>Motor</summary>`
   +fileSel(0,'Sound Motor Start')+fileSel(1,'Sound Motor Loop (Fahrgeräusch)')+fileSel(2,'Sound Motor Shutdown')
   +selF('src',0,'Quelle Einschalten Motor',grp(G_MOTOR,st.src[0]))
   +selF('speed',0,'Quelle Motorspeed',grp(G_SPEED,st.speed))
   +selF('tmode',0,'Motor Mode',flat([[0,'Eine Richtung'],[1,'Zwei Richtungen']],st.tmode))
   +selF('toggle',0,'Motor EIN Modus',flat([[0,'Normal'],[1,'Toggle']],st.toggle))
   +sld('vol',0,'Volumen',0,200,5,st.vol[0],' %')
   +sld('dmin',0,'Drehzahl min',0,200,5,st.dmin,' %')
   +sld('dmax',0,'Drehzahl max',100,600,5,st.dmax,' %')
   +sld('delay',0,'Motor aus Standgas in',0,60,2,st.delay,' s')
   +sld('ramp',0,'Motor Rampe in',0,50,2,st.ramp,' %/s')
   +sld('dead',0,'Standgas Totband',0,50,2,st.dead,' %')
   +`</details>`;
  for(let n=1;n<=8;n++){
    h+=`<details><summary>Sound ${n}</summary>`
     +fileSel(n+2,'Sound-Datei')
     +selF('src',n,'Quelle Einschalten Sound',grp(G_SOUND,st.src[n]))
     +sld('vol',n,'Volumen',0,200,5,st.vol[n],' %')
     +selF('mode',n,'Wiedergabe Sound',flat(MODES,st.mode[n]))
     +`<div class="btnrow"><button class="button button2" onclick="T(${n})">Test Sound</button></div></details>`;
  }
  const ek=st.eksys==4;
  h+=`<details><summary>Einkanal</summary>`
   +(ek?'':selF('ekch',0,'Einkanal Kanal',grp(G_EKCH,st.ekch)))
   +(ek?selF('addr',0,'Modul Adresse',flat(R(0,20).map(n=>[n,n]),st.addr)):'')
   +selF('eksys',0,'RC-System',flat([[0,'FrSky'],[1,'FlySky'],[2,'ELRS (SBUS)'],[3,'Hott'],[4,'ELRS (CRSF)']],st.eksys))
   +(ek?'':selF('ekmode',0,'Einkanal-Mode',flat([[0,'Normal'],[10,'SBUS WM Adr 0'],[11,'SBUS WM Adr 1'],[12,'SBUS WM Adr 2'],[13,'SBUS WM Adr 3']],st.ekmode)))
   +`<p class="small">Änderung des RC-Systems: Speichern und Modul neu starten.</p></details>`;
  h+=`<details><summary>PWM</summary>`
   +row('PWM min (µs)',`<input type="number" min="0" max="4095" value="${st.pmin}" onchange="S('pmin',0,this.value)">`)
   +row('PWM max (µs)',`<input type="number" min="0" max="4095" value="${st.pmax}" onchange="S('pmax',0,this.value)">`)
   +`</details>`;
  h+=`<details><summary>Ebenen Umschaltung</summary>`
   +selF('ebum',0,'Ebenen Umschaltung Kanal',grp(G_SPEED,st.ebum))
   +selF('ebch',0,'Ebenen Kanal',grp(G_SPEED,st.ebch))
   +`</details>`;
  h+=`<details><summary>Hardware</summary>`
   +selF('hw',0,'Hardwareconfig',flat([[0,'V1'],[1,'V2']],st.hw))
   +`<p class="small">Änderung der Hardwareconfig: Speichern und Modul neu starten.</p></details>`;
  h+=`<button class="button button1 full" onclick="saveCfg()">Speichern</button>
   <h2>Voreinstellungen</h2>
   <div class="btnrow"><button class="button button3" onclick="P('sbus')">SBUS</button>
   <button class="button button3" onclick="P('pwm')">PWM</button>
   <button class="button button3" onclick="P('pin')">PIN</button>
   <button class="button button2" onclick="P('reset')">Werkseinstellung</button></div>
   <p class="small">Voreinstellungen ändern die Quellen. Sound-Dateien bleiben zugewiesen (außer Werkseinstellung).</p>
   <h2>Live-Werte</h2><div id="live" class="mono">...</div>`;
  $('app').innerHTML=h;
  document.querySelectorAll('details').forEach((d,i)=>{if(open[i]!==undefined)d.open=open[i];});
  $('ver').textContent=st.ver;
}

// ---- Aktionen -------------------------------------------------------------
let mt=null;
function msg(t,err){const m=$('msg');m.textContent=t;m.className=err?'err':'';m.style.display='block';clearTimeout(mt);mt=setTimeout(()=>m.style.display='none',3500);}
function S(k,i,v){
  fetch('/api/set?k='+k+'&i='+i+'&v='+encodeURIComponent(v)).then(r=>{
    if(!r.ok)throw 0;
    if(Array.isArray(st[k]))st[k][i]=(k=='file')?v:+v; else st[k]=+v;
    if(k=='eksys')render();
    msg('Geändert – mit „Speichern“ dauerhaft sichern');
  }).catch(()=>msg('Fehler beim Setzen',1));
}
function saveCfg(){fetch('/api/save').then(r=>{if(!r.ok)throw 0;msg('Gespeichert');}).catch(()=>msg('Fehler beim Speichern',1));}
function T(n){fetch('/api/test?i='+n).catch(()=>msg('Fehler',1));}
function P(n){
  if(n=='reset'&&!confirm('Alle Einstellungen auf Werkseinstellung zurücksetzen?'))return;
  fetch('/api/preset?n='+n).then(r=>{if(!r.ok)throw 0;msg('Voreinstellung geladen');load();}).catch(()=>msg('Fehler',1));
}
function load(){
  fetch('/api/state').then(r=>r.json()).then(d=>{st=d;render();}).catch(()=>{$('app').textContent='Fehler beim Laden';});
}
function live(){
  if(document.hidden||!st)return;
  fetch('/api/live').then(r=>r.json()).then(d=>{
    const el=$('live');if(!el)return;
    const pct=us=>Math.round(Math.min(100,Math.max(0,(us-st.pmin)*100/Math.max(1,st.pmax-st.pmin))));
    let h='BUS: '+(d.bus?'ok':'kein Signal')+'<br>';
    h+=d.ch.slice(0,8).map((v,i)=>'K'+(i+1)+': '+v).join(' &nbsp; ')+'<br>';
    h+=d.pwm.map((v,i)=>'PWM '+(i+1)+': '+v+' µs → '+pct(v)+' %').join('<br>');
    h+='<br>Einkanal: '+d.ek+' &nbsp; Ebene: '+d.eb;
    el.innerHTML=h;
  }).catch(()=>{});
}
load(); setInterval(live,1000);
</script></body></html>)HTML";

static const char PAGE_FILES[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="UTF-8"><title>ESP32 RC-Sound - Dateien</title>
<meta name="viewport" content="width=device-width, initial-scale=1"><link rel="icon" href="data:,">
<link rel="stylesheet" href="/s.css"></head><body>
<div class="card">
<div class="nav"><a href="/">Konfiguration</a><a href="/files" class="active">Dateien</a><a href="/firmware">Firmware</a></div>
<h1 id="fsn">Speicher</h1>
<h2>WAV-Dateien hochladen</h2>
<input type="file" id="fi" class="file-input" accept=".wav,audio/wav" multiple>
<button class="button button1 full" id="ub" onclick="up()">Upload starten</button>
<progress id="pr" value="0" max="100" style="display:none"></progress>
<p id="us" class="center" style="display:none"></p>
<p class="center">Freier Speicher: <span id="free">...</span></p>
<h2>WAV-Dateien</h2>
<ul id="fl" class="file-list"></ul>
<p id="ds" class="center" style="display:none"></p>
<p class="small">Welche Datei für Motor und Sound 1–8 verwendet wird, stellst du unter „Konfiguration“ ein.<br>
Format: WAV, PCM, 8/16 Bit, mono/stereo, max. 48 kHz.</p>
<p class="small">Firmware Version: <span id="ver">...</span></p>
</div>
<script>
const $=id=>document.getElementById(id);
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
function say(id,t,cls){const e=$(id);e.style.display='block';e.className='center '+(cls||'');e.textContent=t;}
function list(){
  fetch('/api/files').then(r=>r.json()).then(fs=>{
    const ul=$('fl');
    ul.innerHTML=fs.length?'':'<li class="center">Keine WAV-Dateien vorhanden</li>';
    fs.forEach(f=>{
      const li=document.createElement('li');li.className='file-item';
      li.innerHTML=`<span class="file-name">${esc(f.n.slice(1))}<small>${(f.s/1024).toFixed(1)} KB</small></span>
       <div class="file-actions"><button class="button button1">Download</button><button class="button button2">Delete</button></div>`;
      const b=li.querySelectorAll('button');
      b[0].onclick=()=>{location='/download?name='+encodeURIComponent(f.n)};
      b[1].onclick=()=>del(f.n);
      ul.appendChild(li);
    });
  });
}
function sd(){fetch('/api/sd').then(r=>r.json()).then(i=>{if(i.fs)$('fsn').textContent=i.fs;$('free').textContent=((i.total-i.used)/1024).toFixed(1)+' MB von '+(i.total/1024).toFixed(i.total<10240?1:0)+' MB';}).catch(()=>{$('free').textContent='unbekannt';});}
function del(n){
  if(!confirm("Datei '"+n.slice(1)+"' wirklich löschen?"))return;
  fetch('/delete?name='+encodeURIComponent(n)).then(async r=>{
    if(r.ok){say('ds','Gelöscht: '+n.slice(1),'good');list();sd();}
    else say('ds',await r.text(),'bad');
  }).catch(()=>say('ds','Verbindungsfehler','bad'));
}
function one(file){
  return new Promise(res=>{
    const fd=new FormData();fd.append('file',file,file.name);
    const x=new XMLHttpRequest();
    x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);$('pr').value=p;say('us',file.name+': '+p+' %');}};
    x.onload=()=>res({ok:x.status==200,t:x.responseText,n:file.name});
    x.onerror=()=>res({ok:false,t:'Verbindungsfehler',n:file.name});
    x.open('POST','/upload');x.send(fd);
  });
}
async function up(){
  const fs=[...$('fi').files];
  if(!fs.length){alert('Bitte zuerst Dateien auswählen!');return;}
  $('ub').disabled=true;$('pr').style.display='block';
  let msgs=[],bad=false;
  for(const f of fs){
    const r=await one(f);
    if(!r.ok){bad=true;msgs.push(r.n+': '+r.t);}
    else if(r.t.startsWith('WARN')){bad=true;msgs.push(r.n+' hochgeladen, aber '+r.t.slice(6));}
  }
  $('ub').disabled=false;$('pr').style.display='none';$('fi').value='';
  say('us',bad?msgs.join(' | '):(fs.length+' Datei(en) hochgeladen'),bad?'warn':'good');
  list();sd();
}
fetch('/version').then(r=>r.text()).then(v=>$('ver').textContent=v);
list();sd();
</script></body></html>)HTML";

static const char PAGE_FIRMWARE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="UTF-8"><title>ESP32 RC-Sound - Firmware</title>
<meta name="viewport" content="width=device-width, initial-scale=1"><link rel="icon" href="data:,">
<link rel="stylesheet" href="/s.css"></head><body>
<div class="card">
<div class="nav"><a href="/">Konfiguration</a><a href="/files">Dateien</a><a href="/firmware" class="active red">Firmware</a></div>
<h1>Firmware Update</h1>
<h2>Firmware (.bin)</h2>
<input type="file" id="fw" accept=".bin" class="file-input">
<button class="button button2 full" id="fb" onclick="flash()">Firmware flashen</button>
<progress id="pr" value="0" max="100" style="display:none"></progress>
<p id="st" class="center" style="display:none"></p>
<p class="small">Firmware Version: <span id="ver">...</span></p>
</div>
<script>
const $=id=>document.getElementById(id);
function say(t,cls){const e=$('st');e.style.display='block';e.className='center '+(cls||'');e.textContent=t;}
function flash(){
  const f=$('fw').files[0];
  if(!f){alert('Bitte zuerst eine .bin Firmware-Datei auswählen!');return;}
  if(!confirm('Firmware-Update wirklich starten? Das Modul startet danach neu.'))return;
  const fd=new FormData();fd.append('update',f,f.name);
  const x=new XMLHttpRequest();
  $('pr').style.display='block';$('fb').disabled=true;say('Übertragung läuft: 0 %');
  x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);$('pr').value=p;say('Übertragung läuft: '+p+' %');}};
  x.onload=()=>{
    if(x.status==200){say('Update erfolgreich! Modul startet neu ...','good');setTimeout(()=>location='/',8000);}
    else{$('fb').disabled=false;say('Fehler beim Update: '+x.responseText,'bad');}
  };
  x.onerror=()=>{$('fb').disabled=false;say('Verbindungsfehler beim Update!','bad');};
  x.open('POST','/update');x.send(fd);
}
fetch('/version').then(r=>r.text()).then(v=>$('ver').textContent=v);
</script></body></html>)HTML";

// ==========================================================================
// WEBSERVER
// ==========================================================================
void WebServerManager::begin(const char* apSsid, const char* apPassword) {
  if (running) return;

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 1, 1), IPAddress(192, 168, 1, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(apSsid, apPassword);
  esp_wifi_set_ps(WIFI_PS_NONE);
  Serial.print("AP gestartet, IP: ");
  Serial.println(WiFi.softAPIP());

  // Seiten
  server.on("/",         HTTP_GET, []() { server.send_P(200, "text/html", PAGE_CONFIG); });
  server.on("/files",    HTTP_GET, []() { server.send_P(200, "text/html", PAGE_FILES); });
  server.on("/firmware", HTTP_GET, []() { server.send_P(200, "text/html", PAGE_FIRMWARE); });
  server.on("/s.css",    HTTP_GET, []() {
    server.sendHeader("Cache-Control", "max-age=3600");
    server.send_P(200, "text/css", CSS);
  });
  server.on("/version",  HTTP_GET, []() { server.send(200, "text/plain", versionString); });

  // Konfiguration
  server.on("/api/state",  HTTP_GET, apiState);
  server.on("/api/set",    HTTP_GET, apiSet);
  server.on("/api/preset", HTTP_GET, apiPreset);
  server.on("/api/live",   HTTP_GET, apiLive);
  server.on("/api/save",   HTTP_GET, []() { saveConfig(); server.send(200, "text/plain", "OK"); });
  server.on("/api/test",   HTTP_GET, []() {
    int i = server.arg("i").toInt();
    if (i >= 1 && i <= 8) { Sound_on_web[i] = true; server.send(200, "text/plain", "OK"); }
    else server.send(400, "text/plain", "Ungueltig");
  });

  // Dateien (SD)
  server.on("/api/files", HTTP_GET, []() { server.send(200, "application/json", filesJson()); });
  server.on("/api/sd",    HTTP_GET, apiSd);
  server.on("/upload",    HTTP_POST, uploadDone, handleUpload);
  server.on("/delete",    HTTP_GET, deleteFile);
  server.on("/download",  HTTP_GET, downloadFile);

  // Firmware-Update (OTA)
  server.on("/update", HTTP_POST, []() {
    bool err = Update.hasError();
    server.send(err ? 500 : 200, "text/plain", err ? "FAIL" : "OK");
    if (!err) { delay(500); ESP.restart(); }
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Serial.printf("Update Start: %s\n", up.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.end(true)) Serial.printf("Update erfolgreich: %u Bytes\n", (unsigned)up.totalSize);
      else Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_ABORTED) {
      Update.abort();
    }
    yield();
  });

  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });

  server.begin();
  running = true;
}

void WebServerManager::Webpage() {
  if (running) server.handleClient();
}
