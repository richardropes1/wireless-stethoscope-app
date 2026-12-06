/*
 * Wireless Stethoscope — bridge firmware (USB + Wi-Fi + OBD hub)
 *
 * Board: ESP32-WROOM-32U DevKit (the one with the external antenna).
 * Receives the pods' ESP-NOW broadcast packets and forwards them TWO ways:
 *
 *  1. USB serial to the laptop app, at 921600 baud, in this frame format:
 *       0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
 *     Prints "BRIDGE READY" on startup so the app's auto-detect can find it.
 *     This path is unchanged from the original bridge firmware.
 *
 *  2. Wi-Fi to a tablet/phone: the bridge runs an open access point
 *     "Stethoscope" (channel 1, same channel as ESP-NOW) and serves the
 *     web UI at http://192.168.4.1/ — the same 204-byte frames go out as
 *     binary WebSocket messages on /ws. No laptop needed: join the
 *     "Stethoscope" network on the tablet and open the page. The page is
 *     a PWA — "Add to Home screen" in Chrome installs it as a
 *     full-screen app (manifest at /manifest.json, icon at /icon.svg).
 *
 *  3. OBD: the bridge is also a Bluetooth Classic SPP client for the
 *     car's ELM327 dongle (Vgate iCar2). It scans for the dongle by name,
 *     pairs with PIN 1234, initialises it with AT commands, then polls
 *     Mode 01 PIDs in rotation (RPM, speed, coolant, intake, throttle,
 *     load, fuel pressure, manifold pressure, MAF) and forwards the
 *     readings to the laptop as text lines on the USB serial link,
 *     between audio frames:
 *       #OBD RPM=2400 SPD=62 CLT=92 IAT=21 TPS=34 LOAD=45 FP=380 MAP=98 MAF=12.3
 *       #OBDSTAT CONNECTED | SEARCHING | NO_DONGLE | ERROR
 *     The same readings go out on the WebSocket as JSON text
 *     ({"obd":{...}} / {"obdstat":"..."}) so the tablet UI can use them
 *     later. All OBD work runs in its own FreeRTOS task so Bluetooth
 *     discovery and the slow OBD replies never block the audio path.
 *     With no dongle around, the bridge just reports NO_DONGLE and the
 *     app works fine without OBD.
 *
 * Power: USB-powered as before. For standalone tablet use, run it off a
 * USB power bank or any 5 V USB supply.
 *
 * Arduino IDE: ESP32 board package 2.x or 3.x, board "ESP32 Dev Module".
 * Extra libraries (Library Manager):
 *   - ESPAsyncWebServer (by me-no-dev)
 *   - AsyncTCP (by me-no-dev)
 * Match the major version to your ESP32 core: core 3.x -> ESPAsyncWebServer
 * 3.x and AsyncTCP 3.x; core 2.x -> ESPAsyncWebServer 1.2.x and AsyncTCP 1.1.x.
 * BluetoothSerial is part of the ESP32 core — no extra library needed.
 * To pair the dongle: plug the Vgate iCar2 into the car's OBD port and
 * switch the ignition on; the bridge finds it by name and pairs itself.
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <ESPAsyncWebServer.h>
#include <BluetoothSerial.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

#define FRAME_LEN 204   // magic(2) + pod(1) + seq(1) + 200 samples
#define QUEUE_DEPTH 48  // frames of buffering to the laptop

static QueueHandle_t txQueue;
static uint8_t seqNo[5] = {0, 0, 0, 0, 0};  // per-pod sequence counters
static uint32_t rxCount = 0;

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

// ------------------------------------------------------------------ OBD
// Bluetooth Classic SPP client for the car's ELM327 dongle (Vgate iCar2).
// Runs in its own FreeRTOS task so Bluetooth discovery and the slow OBD
// replies never block the audio forwarding in loop(). Readings are passed
// to loop() through obdQueue as short text lines; loop() writes '#...'
// lines to USB serial and '{...}' JSON to the WebSocket. Wi-Fi, ESP-NOW
// and Bluetooth share the one 2.4 GHz radio — the ESP32 coexistence layer
// handles it; OBD traffic is tiny (a few lines a second) so audio is
// unaffected. The laptop app's parser already skips text lines between
// audio frames, so the '#OBD' / '#OBDSTAT' lines need no special handling.

#define OBD_LINE_LEN 192
static QueueHandle_t obdQueue;
static BluetoothSerial SerialBT;

// Dongle Bluetooth names we look for (matched as substrings, case-insens.).
static const char *OBD_NAMES[] = {"Vgate", "OBDII", "OBD2", "iCar"};

// Mode 01 PIDs polled in rotation, in this order.
struct ObdPid { uint8_t pid; const char *key; };
static const ObdPid OBD_PIDS[] = {
  {0x0C, "RPM"}, {0x0D, "SPD"}, {0x05, "CLT"}, {0x0F, "IAT"},
  {0x11, "TPS"}, {0x04, "LOAD"}, {0x0A, "FP"}, {0x0B, "MAP"}, {0x10, "MAF"},
};
static const int OBD_PID_COUNT = sizeof(OBD_PIDS) / sizeof(OBD_PIDS[0]);

// Queue one line for loop() to forward. '#' lines go to USB serial,
// '{...}' JSON lines go to the WebSocket.
static void obdSend(const char *line) {
  if (!obdQueue) return;
  char buf[OBD_LINE_LEN];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  xQueueSend(obdQueue, buf, 0);
}

static void obdStatus(const char *s) {
  char line[64];
  snprintf(line, sizeof(line), "#OBDSTAT %s", s);
  obdSend(line);
  char js[64];
  snprintf(js, sizeof(js), "{\"obdstat\":\"%s\"}", s);
  obdSend(js);
}

// Send one command to the dongle and read until the '>' prompt (or timeout).
// Returns true if the prompt was seen. Reply is the raw text minus the '>'.
static bool obdCmd(const char *cmd, char *resp, size_t len, uint32_t timeoutMs) {
  while (SerialBT.available()) SerialBT.read();  // flush stale input
  SerialBT.print(cmd);
  SerialBT.print("\r");
  size_t n = 0;
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    while (SerialBT.available()) {
      int c = SerialBT.read();
      if (c < 0) break;
      if (c == '>') { resp[n] = 0; return true; }
      if (n + 1 < len) resp[n++] = (char)c;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  resp[n] = 0;
  return false;
}

// Parse a "41 XX ..." reply for one PID into a physical value.
// Units are the raw ELM327 units: RPM rev/min, SPD km/h, CLT/IAT degC,
// TPS/LOAD %, FP/MAP kPa, MAF g/s. The app converts km/h to mph for display.
// Replies keep spaces on (we never send ATS0), so they look like "41 0C 12 34".
static bool obdParse(const char *resp, uint8_t pid, float *out) {
  char want[8];
  snprintf(want, sizeof(want), "41 %02X", pid);
  const char *p = strstr(resp, want);
  if (!p) return false;
  p += strlen(want);
  uint8_t b[4];
  int n = 0;
  while (*p && n < 4) {
    while (*p == ' ' || *p == '\r' || *p == '\n') p++;
    if (!isxdigit((unsigned char)*p)) break;
    char *end;
    long v = strtol(p, &end, 16);
    if (end == p) break;
    b[n++] = (uint8_t)v;
    p = end;
  }
  switch (pid) {
    case 0x0C: if (n < 2) return false; *out = (b[0] * 256 + b[1]) / 4.0f; return true;
    case 0x0D: if (n < 1) return false; *out = b[0]; return true;
    case 0x05:
    case 0x0F: if (n < 1) return false; *out = b[0] - 40; return true;
    case 0x11:
    case 0x04: if (n < 1) return false; *out = b[0] * 100.0f / 255.0f; return true;
    case 0x0A: if (n < 1) return false; *out = b[0] * 3; return true;
    case 0x0B: if (n < 1) return false; *out = b[0]; return true;
    case 0x10: if (n < 2) return false; *out = (b[0] * 256 + b[1]) / 100.0f; return true;
  }
  return false;
}

static void obdTask(void *arg) {
  (void)arg;
  SerialBT.begin("StethoscopeBridge", true);  // Bluetooth Classic, master mode
  char resp[192];
  float values[OBD_PID_COUNT];
  bool valid[OBD_PID_COUNT];
  bool supported[OBD_PID_COUNT];
  for (int i = 0; i < OBD_PID_COUNT; i++) supported[i] = true;

  obdStatus("SEARCHING");
  for (;;) {
    // --- Find and connect to the dongle (retry forever, 10 s apart) ---
    if (!SerialBT.connected()) {
      String dongleName;
      BTScanResults *results = SerialBT.discover(8000);
      if (results) {
        for (int i = 0; i < results->getCount(); i++) {
          BTAdvertisedDevice *d = results->getDevice(i);
          if (!d) continue;
          String name = d->getName();
          String upper = name;
          upper.toUpperCase();
          for (auto n : OBD_NAMES) {
            String needle = n;
            needle.toUpperCase();
            if (upper.indexOf(needle) >= 0) { dongleName = name; break; }
          }
          if (dongleName.length() > 0) break;
        }
        delete results;
      }
      if (dongleName.length() == 0) {
        obdStatus("NO_DONGLE");
        vTaskDelay(pdMS_TO_TICKS(10000));
        continue;
      }
      SerialBT.setPin("1234");
      if (!SerialBT.connect(dongleName)) {
        obdStatus("NO_DONGLE");
        vTaskDelay(pdMS_TO_TICKS(10000));
        continue;
      }
      vTaskDelay(pdMS_TO_TICKS(500));
    }

    // --- Initialise the dongle ---
    bool ok = true;
    ok &= obdCmd("ATZ", resp, sizeof(resp), 3000) && strstr(resp, "ELM327") != nullptr;
    ok &= obdCmd("ATE0", resp, sizeof(resp), 2000);  // echo off
    ok &= obdCmd("ATL0", resp, sizeof(resp), 2000);  // linefeeds off
    ok &= obdCmd("ATSP0", resp, sizeof(resp), 2000); // auto protocol
    if (!ok) {
      SerialBT.disconnect();
      obdStatus("ERROR");
      vTaskDelay(pdMS_TO_TICKS(10000));
      continue;
    }
    obdStatus("CONNECTED");

    // --- Poll PIDs in rotation until the link drops ---
    int errors = 0;
    while (SerialBT.connected()) {
      int validCount = 0;
      for (int i = 0; i < OBD_PID_COUNT; i++) {
        if (!supported[i]) { valid[i] = false; continue; }
        char cmd[8];
        snprintf(cmd, sizeof(cmd), "01 %02X", OBD_PIDS[i].pid);
        if (!obdCmd(cmd, resp, sizeof(resp), 1500)) { errors++; valid[i] = false; continue; }
        if (strstr(resp, "NO DATA") || strstr(resp, "?")) {
          supported[i] = false;  // car does not support this PID — stop asking
          valid[i] = false;
          continue;
        }
        float v;
        if (obdParse(resp, OBD_PIDS[i].pid, &v)) {
          values[i] = v;
          valid[i] = true;
          validCount++;
        } else {
          valid[i] = false;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
      }
      if (validCount > 0) {
        errors = 0;
        char line[OBD_LINE_LEN];
        size_t off = 0;
        off += snprintf(line + off, sizeof(line) - off, "#OBD");
        for (int i = 0; i < OBD_PID_COUNT; i++) {
          if (!valid[i]) continue;
          if (OBD_PIDS[i].pid == 0x10) {
            off += snprintf(line + off, sizeof(line) - off, " %s=%.1f", OBD_PIDS[i].key, values[i]);
          } else {
            off += snprintf(line + off, sizeof(line) - off, " %s=%d", OBD_PIDS[i].key, (int)(values[i] + 0.5f));
          }
        }
        obdSend(line);
        char js[OBD_LINE_LEN];
        off = 0;
        off += snprintf(js + off, sizeof(js) - off, "{\"obd\":{");
        bool first = true;
        for (int i = 0; i < OBD_PID_COUNT; i++) {
          if (!valid[i]) continue;
          // JSON keys in lowercase: rpm, spd, clt, iat, tps, load, fp, map, maf
          char key[8];
          size_t k = 0;
          for (const char *s = OBD_PIDS[i].key; *s && k < sizeof(key) - 1; s++) key[k++] = tolower((unsigned char)*s);
          key[k] = 0;
          if (!first) off += snprintf(js + off, sizeof(js) - off, ",");
          first = false;
          if (OBD_PIDS[i].pid == 0x10) {
            off += snprintf(js + off, sizeof(js) - off, "\"%s\":%.1f", key, values[i]);
          } else {
            off += snprintf(js + off, sizeof(js) - off, "\"%s\":%d", key, (int)(values[i] + 0.5f));
          }
        }
        off += snprintf(js + off, sizeof(js) - off, "}}");
        obdSend(js);
      } else {
        errors++;
        if (errors >= 3) {
          SerialBT.disconnect();
          obdStatus("ERROR");
          break;
        }
      }
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    // Link dropped (or we broke out above): loop back to discovery.
    obdStatus("SEARCHING");
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

// __WEB_UI_BEGIN__
// Embedded by tools/embed_web_ui.py from web/index.html — do not edit by hand.
const char INDEX_HTML[] PROGMEM = R"STETH_HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>Wireless Stethoscope</title>
<link rel="manifest" href="/manifest.json">
<link rel="icon" href="/icon.svg" type="image/svg+xml">
<link rel="apple-touch-icon" href="/icon.svg">
<meta name="theme-color" content="#0b0e14">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Stethoscope">
<style>
*{box-sizing:border-box}
html,body{height:100%}
body{margin:0;background:#0b0e14;color:#e6e9f0;font-family:system-ui,-apple-system,'Segoe UI',Roboto,Arial,sans-serif;height:100dvh;overflow:hidden;display:flex;flex-direction:column}
header{display:flex;align-items:center;gap:12px;padding:10px 14px;background:#10141f;border-bottom:1px solid #232a3d;flex:0 0 auto}
header h1{font-size:18px;margin:0}
.tag{font-size:12px;color:#9aa3b8}
#status{margin-left:auto;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:600;background:#5a3b00;color:#ffb020}
#status.ok{background:#0d3b1e;color:#3ddc84}
#status.bad{background:#4a1116;color:#ff6b81}
#controls{display:flex;flex-wrap:wrap;gap:16px;align-items:center;padding:10px 14px;background:#0f1320;border-bottom:1px solid #232a3d;flex:0 0 auto}
#controls label{font-size:13px;color:#9aa3b8;display:flex;align-items:center;gap:6px}
#controls input[type=range]{width:140px;height:28px}
#controls .val{color:#e6e9f0;font-weight:600;min-width:38px}
#recBtn{padding:12px 22px;border-radius:10px;border:1px solid #c0392b;background:#c0392b;color:#fff;font-weight:700;font-size:16px;cursor:pointer;min-height:48px}
#recBtn.on{background:#7a1f16;border-color:#7a1f16}
#panels{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px;padding:10px 14px;flex:1 1 auto;min-height:0}
@media (min-width:1000px){#panels{grid-template-columns:repeat(4,1fr)}}
.panel{background:#141926;border:1px solid #232a3d;border-radius:10px;padding:12px;cursor:pointer;min-height:0;display:flex;flex-direction:column}
.panel.sel{border-color:#4cc2ff;box-shadow:0 0 0 1px #4cc2ff}
.phead{display:flex;align-items:center;gap:8px}
.label{background:transparent;border:1px solid transparent;color:#e6e9f0;font-size:15px;font-weight:700;width:140px;padding:2px 4px;border-radius:4px}
.label:focus{border-color:#4cc2ff;outline:none;background:#0b0e14}
.stats{margin-left:auto;font-size:11px;color:#9aa3b8;white-space:nowrap}
.meter{height:8px;background:#0b0e14;border-radius:4px;margin:8px 0;overflow:hidden}
.meterfill{height:100%;width:0%;background:#3ddc84;border-radius:4px;transition:width .05s linear}
canvas.spec{width:100%;flex:1 1 auto;min-height:70px;display:block;background:#0d1119;border-radius:6px}
.pfoot{display:flex;justify-content:space-between;font-size:12px;color:#9aa3b8;margin-top:6px}
#waveWrap{margin:0 14px 10px;background:#141926;border:1px solid #232a3d;border-radius:10px;padding:10px;flex:0 0 auto}
#waveWrap h2{margin:0 0 6px;font-size:14px}
#wave{width:100%;height:170px;display:block;background:#0d1119;border-radius:6px}
.waveaxis{display:flex;justify-content:space-between;font-size:11px;color:#9aa3b8;margin-top:4px}
#events{margin:0 14px 14px;background:#141926;border:1px solid #232a3d;border-radius:10px;padding:10px;flex:0 0 150px;min-height:0;display:flex;flex-direction:column}
#events h2{margin:0 0 6px;font-size:14px}
#eventList{list-style:none;margin:0;padding:0;flex:1 1 auto;min-height:0;overflow-y:auto;font-size:13px}
#eventList li{padding:3px 0;border-bottom:1px solid #1e2436}
#eventList li:first-child{color:#ffb020}
#test-results{display:none;white-space:pre-wrap;font-size:12px;background:#000;color:#3ddc84;padding:10px;margin:0 14px 14px;border-radius:8px}
.hint{font-size:12px;color:#9aa3b8;padding:0 14px 12px;flex:0 0 auto}
@media (max-height:700px){.hint{display:none}#events{flex-basis:110px}#wave{height:130px}canvas.spec{min-height:56px}}
</style>
</head>
<body>
<header>
  <h1>Wireless Stethoscope</h1><span class="tag">4-channel &middot; ESP-NOW</span>
  <span id="status">Connecting&hellip;</span>
</header>
<div id="controls">
  <label>Volume <input type="range" id="vol" min="0" max="100" value="80"><span class="val" id="volVal">80%</span></label>
  <label>Peak threshold <input type="range" id="thr" min="10" max="95" value="70"><span class="val" id="thrVal">70%</span></label>
  <button id="recBtn">&#9679; Record</button>
  <span id="recState"></span>
</div>
<div id="panels">
  <section class="panel sel" id="panel1" data-pod="1">
    <div class="phead"><input class="label" data-pod="1" value="Pod 1" maxlength="24"><span class="stats"><span class="pps">0 pkt/s</span> &middot; <span class="drop">0 drops</span></span></div>
    <div class="meter"><div class="meterfill" id="meter1"></div></div>
    <canvas class="spec" id="spec1" width="600" height="140"></canvas>
    <div class="pfoot"><span class="peakfreq" id="pf1">&mdash; Hz</span><span class="level" id="lv1">0%</span></div>
  </section>
  <section class="panel" id="panel2" data-pod="2">
    <div class="phead"><input class="label" data-pod="2" value="Pod 2" maxlength="24"><span class="stats"><span class="pps">0 pkt/s</span> &middot; <span class="drop">0 drops</span></span></div>
    <div class="meter"><div class="meterfill" id="meter2"></div></div>
    <canvas class="spec" id="spec2" width="600" height="140"></canvas>
    <div class="pfoot"><span class="peakfreq" id="pf2">&mdash; Hz</span><span class="level" id="lv2">0%</span></div>
  </section>
  <section class="panel" id="panel3" data-pod="3">
    <div class="phead"><input class="label" data-pod="3" value="Pod 3" maxlength="24"><span class="stats"><span class="pps">0 pkt/s</span> &middot; <span class="drop">0 drops</span></span></div>
    <div class="meter"><div class="meterfill" id="meter3"></div></div>
    <canvas class="spec" id="spec3" width="600" height="140"></canvas>
    <div class="pfoot"><span class="peakfreq" id="pf3">&mdash; Hz</span><span class="level" id="lv3">0%</span></div>
  </section>
  <section class="panel" id="panel4" data-pod="4">
    <div class="phead"><input class="label" data-pod="4" value="Pod 4" maxlength="24"><span class="stats"><span class="pps">0 pkt/s</span> &middot; <span class="drop">0 drops</span></span></div>
    <div class="meter"><div class="meterfill" id="meter4"></div></div>
    <canvas class="spec" id="spec4" width="600" height="140"></canvas>
    <div class="pfoot"><span class="peakfreq" id="pf4">&mdash; Hz</span><span class="level" id="lv4">0%</span></div>
  </section>
</div>
<div id="waveWrap">
  <h2 id="waveTitle">Waveform &mdash; Pod 1 (last 10 s)</h2>
  <canvas id="wave" width="1200" height="220"></canvas>
  <div class="waveaxis"><span>&minus;10 s</span><span>now</span></div>
</div>
<div id="events">
  <h2>Peak events</h2>
  <ul id="eventList"></ul>
</div>
<div class="hint">Tap a channel panel to listen to it and show it on the waveform. Join the <b>Stethoscope</b> Wi-Fi network and open <b>http://192.168.4.1/</b>. The same bridge still works with the laptop app over USB.</div>
<div id="test-results"></div>
<script>
'use strict';
/* Wireless Stethoscope — tablet web UI.
   Talks to the bridge over WebSocket (ws://<bridge>/ws). The bridge
   forwards each pod's ESP-NOW packet as a 204-byte binary frame:
   0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
   Samples are unsigned, centred at 128, sampled at 16 kHz. */
var SAMPLE_RATE = 16000, PACKET_SAMPLES = 200, FRAME_LEN = 204, WAVE_SECONDS = 10;
var FFT_SIZE = 1024;
var COLORS = {1:'#4cc2ff', 2:'#ffb020', 3:'#3ddc84', 4:'#ff6b81'};
var params = new URLSearchParams(location.search);
var TEST_MODE = params.get('test') === '1';
var WS_URL = params.get('ws') || ('ws://' + location.hostname + '/ws');

var windowErrors = [];
window.addEventListener('error', function(e){ windowErrors.push(String(e.message)); });

/* Circular sample buffer (floats, -1..1), oldest-first access. */
function Ring(cap){
  this.buf = new Float32Array(cap);
  this.cap = cap; this.w = 0; this.n = 0;
}
Ring.prototype.push = function(chunk){
  for (var i = 0; i < chunk.length; i++){
    this.buf[this.w] = chunk[i];
    this.w++;
    if (this.w >= this.cap) this.w = 0;
    if (this.n < this.cap) this.n++;
  }
};
Ring.prototype.sampleAt = function(idx){ /* idx: 0 = oldest kept */
  var start = this.w - this.n;
  start %= this.cap; if (start < 0) start += this.cap;
  return this.buf[(start + idx) % this.cap];
};
Ring.prototype.latest = function(count){
  var m = Math.min(count, this.n);
  var out = new Float32Array(m);
  var start = this.w - m;
  start %= this.cap; if (start < 0) start += this.cap;
  for (var i = 0; i < m; i++) out[i] = this.buf[(start + i) % this.cap];
  return out;
};

function makeChannel(pod){
  return {
    pod: pod, label: 'Pod ' + pod,
    ring: new Ring(SAMPLE_RATE * WAVE_SECONDS),
    recChunks: [],
    packetTimes: [], lastSeq: null, dropouts: 0, packets: 0,
    levelPeak: 0, levelRms: 0, peakFreq: 0,
    fftBuf: new Float32Array(FFT_SIZE),
    fftRe: new Float32Array(FFT_SIZE), fftIm: new Float32Array(FFT_SIZE),
    spectraDrawn: 0,
    episodeActive: false, episodeMax: 0, episodeMaxTime: 0,
    episodeBelowSince: 0, lastEventTime: 0,
    markers: []
  };
}
var channels = {1: makeChannel(1), 2: makeChannel(2), 3: makeChannel(3), 4: makeChannel(4)};
var selectedPod = 1;
var volume = 80, threshold = 70;
var recording = false, recStartWall = 0, recStamp = '', recEvents = [];
var eventLog = [];
var ws = null, wsConnected = false;

/* In-place iterative radix-2 FFT (re, im are Float32Arrays, length power of 2). */
function fft(re, im){
  var n = re.length, i, j, k, len, bit, t;
  for (i = 1, j = 0; i < n; i++){
    bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j){ t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (len = 2; len <= n; len <<= 1){
    var ang = -2 * Math.PI / len;
    var wr = Math.cos(ang), wi = Math.sin(ang);
    for (i = 0; i < n; i += len){
      var cwr = 1, cwi = 0;
      for (k = 0; k < len / 2; k++){
        var ur = re[i+k], ui = im[i+k];
        var vr = re[i+k+len/2]*cwr - im[i+k+len/2]*cwi;
        var vi = re[i+k+len/2]*cwi + im[i+k+len/2]*cwr;
        re[i+k] = ur + vr; im[i+k] = ui + vi;
        re[i+k+len/2] = ur - vr; im[i+k+len/2] = ui - vi;
        var nwr = cwr*wr - cwi*wi; cwi = cwr*wi + cwi*wr; cwr = nwr;
      }
    }
  }
}

/* ------------------------------------------------------------------ status */
var statusEl = document.getElementById('status');
function setStatus(state, text){
  statusEl.textContent = text;
  statusEl.className = state === 'ok' ? 'ok' : (state === 'bad' ? 'bad' : '');
}

/* ------------------------------------------------------------------ websocket */
function connect(){
  try { ws = new WebSocket(WS_URL); } catch (e){ setStatus('bad', 'No connection'); setTimeout(connect, 2000); return; }
  ws.binaryType = 'arraybuffer';
  ws.onopen = function(){ wsConnected = true; setStatus('ok', 'Connected'); };
  ws.onmessage = function(ev){
    if (typeof ev.data === 'string') return; /* hello / text frames ignored */
    onFrame(ev.data);
  };
  ws.onclose = function(){
    wsConnected = false; setStatus('', 'Reconnecting\u2026');
    setTimeout(connect, 2000);
  };
  ws.onerror = function(){ try { ws.close(); } catch (e){} };
}

/* ------------------------------------------------------------------ frames */
function onFrame(data){
  if (!data || data.byteLength !== FRAME_LEN) return;
  var b = new Uint8Array(data);
  if (b[0] !== 0xAA || b[1] !== 0x55) return;
  var pod = b[2];
  if (pod < 1 || pod > 4) return;
  var ch = channels[pod];
  var seq = b[3];
  if (ch.lastSeq !== null){
    var expected = (ch.lastSeq + 1) & 0xFF;
    if (seq !== expected) ch.dropouts += (seq - expected) & 0xFF;
  }
  ch.lastSeq = seq;
  ch.packets++;
  ch.packetTimes.push(performance.now() / 1000);
  var samples = new Float32Array(PACKET_SAMPLES);
  var peak = 0, sum = 0;
  for (var i = 0; i < PACKET_SAMPLES; i++){
    var v = (b[4 + i] - 128) / 127;
    samples[i] = v;
    var a = v < 0 ? -v : v;
    if (a > peak) peak = a;
    sum += v * v;
  }
  ch.levelPeak = peak * 100;
  ch.levelRms = Math.sqrt(sum / PACKET_SAMPLES) * 100;
  ch.ring.push(samples);
  ch.fftBuf.copyWithin(0, PACKET_SAMPLES);
  ch.fftBuf.set(samples, FFT_SIZE - PACKET_SAMPLES);
  if (recording) ch.recChunks.push(samples);
  if (pod === selectedPod) feedAudio(samples);
  peakTrack(ch, ch.levelPeak, Date.now() / 1000);
}

/* ------------------------------------------------------------------ peaks */
function fmtClock(t){
  var d = new Date(t * 1000);
  function p(n){ return (n < 10 ? '0' : '') + n; }
  return p(d.getHours()) + ':' + p(d.getMinutes()) + ':' + p(d.getSeconds());
}
function fmtOffset(s){
  var m = Math.floor(s / 60), ss = Math.floor(s % 60);
  return (m < 10 ? '0' : '') + m + ':' + (ss < 10 ? '0' : '') + ss;
}
function peakTrack(ch, pct, t){
  if (pct >= threshold){
    if (!ch.episodeActive){
      ch.episodeActive = true; ch.episodeMax = pct; ch.episodeMaxTime = t;
    } else if (pct > ch.episodeMax){
      ch.episodeMax = pct; ch.episodeMaxTime = t;
    }
    ch.episodeBelowSince = 0;
  } else if (ch.episodeActive){
    if (!ch.episodeBelowSince) ch.episodeBelowSince = t;
    else if (t - ch.episodeBelowSince > 0.2){
      ch.episodeActive = false;
      if (t - ch.lastEventTime > 1.0){
        ch.lastEventTime = t;
        logPeak(ch, ch.episodeMax, ch.episodeMaxTime);
      }
    }
  }
}
function logPeak(ch, pct, t){
  var text = fmtClock(t) + ' \u2014 CH' + ch.pod + ' (' + ch.label + ') peak ' + Math.round(pct) + '%';
  if (recording){
    text += ' (rec +' + fmtOffset(Math.max(0, t - recStartWall)) + ')';
  }
  ch.markers.push({t: t, pct: pct});
  eventLog.push(text);
  if (recording) recEvents.push(text);
  var li = document.createElement('li');
  li.textContent = text;
  var list = document.getElementById('eventList');
  list.insertBefore(li, list.firstChild);
  while (list.children.length > 60) list.removeChild(list.lastChild);
}

/* ------------------------------------------------------------------ rendering */
var specCtx = {}, waveCtx = document.getElementById('wave').getContext('2d');
for (var p = 1; p <= 4; p++) specCtx[p] = document.getElementById('spec' + p).getContext('2d');

function drawSpectrum(ch){
  var ctx = specCtx[ch.pod];
  var W = ctx.canvas.width, H = ctx.canvas.height;
  var N = FFT_SIZE, re = ch.fftRe, im = ch.fftIm;
  for (var i = 0; i < N; i++){
    var w = 0.5 * (1 - Math.cos(2 * Math.PI * i / (N - 1)));
    re[i] = ch.fftBuf[i] * w; im[i] = 0;
  }
  fft(re, im);
  ctx.fillStyle = '#0d1119'; ctx.fillRect(0, 0, W, H);
  var bars = 48, maxMag = 0, maxBin = 0;
  var mags = new Float32Array(N / 2);
  for (var k = 1; k < N / 2; k++){
    var m = Math.sqrt(re[k]*re[k] + im[k]*im[k]);
    mags[k] = m;
    if (m > maxMag){ maxMag = m; maxBin = k; }
  }
  ch.peakFreq = maxBin * SAMPLE_RATE / N;
  var bw = W / bars;
  ctx.fillStyle = COLORS[ch.pod];
  for (var bIdx = 0; bIdx < bars; bIdx++){
    var lo = Math.floor(Math.pow(bIdx / bars, 1.6) * (N / 2));
    var hi = Math.floor(Math.pow((bIdx + 1) / bars, 1.6) * (N / 2));
    if (hi <= lo) hi = lo + 1;
    var bm = 0;
    for (var k2 = lo; k2 < hi && k2 < N / 2; k2++) if (mags[k2] > bm) bm = mags[k2];
    var h = maxMag > 0 ? (Math.log(1 + bm) / Math.log(1 + maxMag)) * H : 0;
    if (h > 0) ctx.fillRect(bIdx * bw + 1, H - h, bw - 2, h);
  }
  ch.spectraDrawn++;
}

function drawWave(ch){
  var ctx = waveCtx;
  var W = ctx.canvas.width, H = ctx.canvas.height;
  ctx.fillStyle = '#0d1119'; ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = '#232a3d'; ctx.beginPath();
  ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();
  var thrY = (threshold / 100) * (H / 2);
  ctx.strokeStyle = '#5a3b00'; ctx.setLineDash([4, 4]); ctx.beginPath();
  ctx.moveTo(0, H / 2 - thrY); ctx.lineTo(W, H / 2 - thrY);
  ctx.moveTo(0, H / 2 + thrY); ctx.lineTo(W, H / 2 + thrY); ctx.stroke();
  ctx.setLineDash([]);
  var n = ch.ring.n;
  if (n < 2) return;
  var total = Math.min(n, SAMPLE_RATE * WAVE_SECONDS);
  ctx.fillStyle = COLORS[ch.pod];
  for (var x = 0; x < W; x++){
    var i0 = Math.floor(x / W * total), i1 = Math.floor((x + 1) / W * total);
    if (i1 <= i0) i1 = i0 + 1;
    var mn = 1, mx = -1;
    for (var i = i0; i < i1 && i < total; i++){
      var v = ch.ring.sampleAt(ch.ring.n - total + i);
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    var y1 = (1 - (mx + 1) / 2) * H, y2 = (1 - (mn + 1) / 2) * H;
    ctx.fillRect(x, y1, 1, Math.max(1, y2 - y1));
  }
  /* Peak markers: red vertical lines at events inside the last 10 s. */
  var now = Date.now() / 1000;
  ctx.fillStyle = '#ff5b5b';
  for (var m = 0; m < ch.markers.length; m++){
    var age = now - ch.markers[m].t;
    if (age < 0 || age > WAVE_SECONDS) continue;
    var mx2 = W - (age / WAVE_SECONDS) * W;
    ctx.fillRect(mx2, 0, 2, H);
  }
}

var lastStats = 0;
function renderLoop(){
  for (var p = 1; p <= 4; p++){
    var ch = channels[p];
    drawSpectrum(ch);
    var mEl = document.getElementById('meter' + p);
    if (mEl) mEl.style.width = Math.min(100, ch.levelPeak) + '%';
  }
  drawWave(channels[selectedPod]);
  var nowMs = performance.now();
  if (nowMs - lastStats > 250){
    lastStats = nowMs;
    var nowS = nowMs / 1000;
    for (var p2 = 1; p2 <= 4; p2++){
      var ch2 = channels[p2];
      var panel = document.getElementById('panel' + p2);
      var ppsEl = panel.querySelector('.pps'), dropEl = panel.querySelector('.drop');
      var recent = 0;
      for (var i = ch2.packetTimes.length - 1; i >= 0; i--){
        if (nowS - ch2.packetTimes[i] <= 1.0) recent++; else break;
      }
      while (ch2.packetTimes.length && nowS - ch2.packetTimes[0] > 2.0) ch2.packetTimes.shift();
      if (ppsEl) ppsEl.textContent = recent + ' pkt/s';
      if (dropEl) dropEl.textContent = ch2.dropouts + ' drops';
      var pfEl = document.getElementById('pf' + p2);
      if (pfEl) pfEl.textContent = ch2.peakFreq > 0 ? Math.round(ch2.peakFreq) + ' Hz' : '\u2014 Hz';
      var lvEl = document.getElementById('lv' + p2);
      if (lvEl) lvEl.textContent = Math.round(ch2.levelPeak) + '%';
    }
  }
  requestAnimationFrame(renderLoop);
}

/* ------------------------------------------------------------------ audio */
var audioCtx = null, audioGain = null, audioNode = null;
var aq = [], aqPos = 0; /* chunk queue for the selected channel */
function ensureAudio(){
  if (audioCtx){
    if (audioCtx.state === 'suspended') audioCtx.resume();
    return;
  }
  var AC = window.AudioContext || window.webkitAudioContext;
  if (!AC) return;
  audioCtx = new AC({sampleRate: SAMPLE_RATE});
  audioGain = audioCtx.createGain();
  audioGain.gain.value = volume / 100;
  audioGain.connect(audioCtx.destination);
  audioNode = audioCtx.createScriptProcessor(4096, 1, 1);
  audioNode.onaudioprocess = function(e){
    var out = e.outputBuffer.getChannelData(0);
    for (var i = 0; i < out.length; i++){
      while (aq.length && aqPos >= aq[0].length){ aq.shift(); aqPos = 0; }
      out[i] = aq.length ? aq[0][aqPos++] : 0;
    }
  };
  audioNode.connect(audioGain);
}
function feedAudio(samples){
  if (!audioCtx) return;
  aq.push(samples);
  if (aq.length > 60){ aq.shift(); aqPos = 0; } /* cap latency if starved */
}

/* ------------------------------------------------------------------ recording */
function stampNow(){
  var d = new Date();
  function p(n){ return (n < 10 ? '0' : '') + n; }
  return d.getFullYear() + String(d.getMonth() + 1).padStart(2, '0') + String(d.getDate()).padStart(2, '0') +
    '_' + p(d.getHours()) + p(d.getMinutes()) + p(d.getSeconds());
}
function encodeWav(samples){
  var n = samples.length;
  var buf = new ArrayBuffer(44 + n * 2);
  var v = new DataView(buf);
  function str(off, s){ for (var i = 0; i < s.length; i++) v.setUint8(off + i, s.charCodeAt(i)); }
  str(0, 'RIFF'); v.setUint32(4, 36 + n * 2, true); str(8, 'WAVE');
  str(12, 'fmt '); v.setUint32(16, 16, true); v.setUint16(20, 1, true);
  v.setUint16(22, 1, true); v.setUint32(24, SAMPLE_RATE, true);
  v.setUint32(28, SAMPLE_RATE * 2, true); v.setUint16(32, 2, true);
  v.setUint16(34, 16, true); str(36, 'data'); v.setUint32(40, n * 2, true);
  for (var i = 0; i < n; i++){
    var s = Math.max(-1, Math.min(1, samples[i]));
    v.setInt16(44 + i * 2, s < 0 ? s * 0x8000 : s * 0x7FFF, true);
  }
  return new Blob([buf], {type: 'audio/wav'});
}
function downloadBlob(blob, name){
  try {
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(function(){ URL.revokeObjectURL(a.href); }, 5000);
  } catch (e){ windowErrors.push('download: ' + e.message); }
}
function toggleRecord(){
  var btn = document.getElementById('recBtn');
  var stateEl = document.getElementById('recState');
  if (!recording){
    recording = true;
    recStartWall = Date.now() / 1000;
    recStamp = stampNow();
    recEvents = [];
    for (var p = 1; p <= 4; p++) channels[p].recChunks = [];
    btn.textContent = '\u25a0 Stop';
    btn.classList.add('on');
    stateEl.textContent = 'Recording\u2026';
    var li = document.createElement('li');
    li.textContent = fmtClock(recStartWall) + ' \u2014 Recording started';
    var list = document.getElementById('eventList');
    list.insertBefore(li, list.firstChild);
  } else {
    recording = false;
    btn.textContent = '\u25cf Record';
    btn.classList.remove('on');
    stateEl.textContent = '';
    finishRecording();
  }
}
function finishRecording(){
  var sizes = {};
  var files = [];
  for (var p = 1; p <= 4; p++){
    var ch = channels[p];
    if (!ch.recChunks.length) continue;
    var total = 0;
    for (var i = 0; i < ch.recChunks.length; i++) total += ch.recChunks[i].length;
    var all = new Float32Array(total);
    var off = 0;
    for (var j = 0; j < ch.recChunks.length; j++){ all.set(ch.recChunks[j], off); off += ch.recChunks[j].length; }
    var blob = encodeWav(all);
    sizes[p] = blob.size;
    files.push({blob: blob, name: 'stethoscope_CH' + p + '_' + recStamp + '.wav'});
  }
  var txt = 'Wireless Stethoscope recording ' + recStamp + '\n' +
    'Started ' + fmtClock(recStartWall) + '\n' +
    recEvents.join('\n') + '\n';
  files.push({blob: new Blob([txt], {type: 'text/plain'}), name: 'stethoscope_events_' + recStamp + '.txt'});
  window.__wavSizes = sizes;
  files.forEach(function(f, idx){
    setTimeout(function(){ downloadBlob(f.blob, f.name); }, idx * 400);
  });
}

/* ------------------------------------------------------------------ UI wiring */
function selectPod(pod){
  selectedPod = pod;
  aq = []; aqPos = 0;
  for (var p = 1; p <= 4; p++){
    document.getElementById('panel' + p).classList.toggle('sel', p === pod);
  }
  document.getElementById('waveTitle').textContent =
    'Waveform \u2014 ' + channels[pod].label + ' (last 10 s)';
}
for (var p = 1; p <= 4; p++){
  (function(pod){
    var panel = document.getElementById('panel' + pod);
    panel.addEventListener('click', function(){ selectPod(pod); ensureAudio(); });
    var input = panel.querySelector('.label');
    input.addEventListener('click', function(e){ e.stopPropagation(); });
    input.addEventListener('change', function(){
      var v = input.value.trim() || ('Pod ' + pod);
      channels[pod].label = v;
      try { localStorage.setItem('steth-label-' + pod, v); } catch (e){}
      document.getElementById('waveTitle').textContent =
        'Waveform \u2014 ' + channels[selectedPod].label + ' (last 10 s)';
    });
    try {
      var saved = localStorage.getItem('steth-label-' + pod);
      if (saved){ channels[pod].label = saved; input.value = saved; }
    } catch (e){}
  })(p);
}
document.getElementById('vol').addEventListener('input', function(e){
  volume = parseInt(e.target.value, 10);
  document.getElementById('volVal').textContent = volume + '%';
  if (audioGain) audioGain.gain.value = volume / 100;
});
document.getElementById('thr').addEventListener('input', function(e){
  threshold = parseInt(e.target.value, 10);
  document.getElementById('thrVal').textContent = threshold + '%';
});
document.getElementById('recBtn').addEventListener('click', function(){ toggleRecord(); });

/* ------------------------------------------------------------------ test mode */
if (TEST_MODE){
  setTimeout(function(){ toggleRecord(); }, 2000);
  setTimeout(function(){ if (recording) toggleRecord(); }, 8000);
  setTimeout(function(){
    var res = {
      wsConnected: wsConnected, packets: {}, spectra: {}, peakFreq: {},
      waveformSamples: channels[selectedPod].ring.n,
      peakEvents: eventLog.length, wavBytes: window.__wavSizes || {},
      errors: windowErrors
    };
    for (var p = 1; p <= 4; p++){
      res.packets[p] = channels[p].packets;
      res.spectra[p] = channels[p].spectraDrawn;
      res.peakFreq[p] = Math.round(channels[p].peakFreq);
    }
    window.__testResults = res;
    var el = document.getElementById('test-results');
    el.style.display = 'block';
    el.textContent = JSON.stringify(res, null, 2);
    document.title = 'TESTDONE';
  }, 11000);
}

setStatus('', 'Connecting\u2026');
connect();
requestAnimationFrame(renderLoop);
</script>
</body>
</html>
)STETH_HTML";
// __WEB_UI_END__

// __MANIFEST_BEGIN__
// Embedded by tools/embed_web_ui.py from web/manifest.json — do not edit by hand.
const char MANIFEST_JSON[] PROGMEM = R"STETH_MANIFEST(
{"background_color":"#0b0e14","description":"Four-channel wireless automotive stethoscope. See and hear bearing, injector and belt noises on your tablet.","display":"standalone","icons":[{"purpose":"any","sizes":"192x192","src":"/icon.svg","type":"image/svg+xml"},{"purpose":"any","sizes":"512x512","src":"/icon.svg","type":"image/svg+xml"}],"name":"Wireless Stethoscope","scope":"/","short_name":"Stethoscope","start_url":"/","theme_color":"#0b0e14"})STETH_MANIFEST";
// __MANIFEST_END__

// __ICON_BEGIN__
// Embedded by tools/embed_web_ui.py from web/icon.svg — do not edit by hand.
const char ICON_SVG[] PROGMEM = R"STETH_ICON(
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512">
  <rect width="512" height="512" rx="96" fill="#10141f"/>
  <rect x="10" y="10" width="492" height="492" rx="86" fill="none" stroke="#232a3d" stroke-width="10"/>
  <polyline points="48,256 104,256 136,176 168,336 200,208 232,304 264,256 296,256 328,144 360,368 392,224 424,288 464,256" fill="none" stroke="#4cc2ff" stroke-width="26" stroke-linecap="round" stroke-linejoin="round"/>
  <circle cx="328" cy="144" r="14" fill="#ffb020"/>
</svg>
)STETH_ICON";
// __ICON_END__

// ESP-NOW receive callback. Runs in the Wi-Fi task, so it only copies the
// packet into a queue — the main loop does the (slow) serial writing.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
  (void)mac;
#endif
  if (len != 201) return;             // pod packet: pod + 200 samples
  uint8_t pod = data[0];
  if (pod < 1 || pod > 4) return;

  uint8_t frame[FRAME_LEN];
  frame[0] = 0xAA;
  frame[1] = 0x55;
  frame[2] = pod;
  frame[3] = seqNo[pod]++;
  memcpy(&frame[4], &data[1], 200);
  xQueueSend(txQueue, frame, 0);      // drop the frame if the queue is full

  if ((++rxCount % 20) == 0) {       // visible blink, not a blur
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  (void)server; (void)arg; (void)data; (void)len;
  if (type == WS_EVT_CONNECT) {
    client->text("{\"type\":\"hello\",\"bridge\":\"ready\"}");
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(921600);
  delay(500);

  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);  // same channel as pods
  esp_wifi_set_ps(WIFI_PS_NONE);                   // no power-save latency
  WiFi.softAP("Stethoscope", nullptr, 1);          // open AP, channel 1

  if (esp_now_init() != ESP_OK) {
    Serial.println("BRIDGE ERROR: ESP-NOW init failed");
    while (true) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(200);
    }
  }
  txQueue = xQueueCreate(QUEUE_DEPTH, FRAME_LEN);
  esp_now_register_recv_cb(onReceive);

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", (const uint8_t *)INDEX_HTML,
                    strlen_P(INDEX_HTML));
  });
  server.on("/manifest.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "application/manifest+json",
                    (const uint8_t *)MANIFEST_JSON, strlen_P(MANIFEST_JSON));
  });
  server.on("/icon.svg", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send_P(200, "image/svg+xml", (const uint8_t *)ICON_SVG,
                    strlen_P(ICON_SVG));
  });
  server.onNotFound([](AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", (const uint8_t *)INDEX_HTML,
                    strlen_P(INDEX_HTML));
  });
  server.begin();

  // ---- OBD: Bluetooth Classic client for the car's ELM327 dongle ----
  obdQueue = xQueueCreate(8, OBD_LINE_LEN);
  xTaskCreatePinnedToCore(obdTask, "obd", 8192, NULL, 1, NULL, 0);

  Serial.println("BRIDGE READY");
}

void loop() {
  uint8_t frame[FRAME_LEN];
  while (xQueueReceive(txQueue, frame, 0) == pdTRUE) {
    Serial.write(frame, FRAME_LEN);   // laptop app path — unchanged
    ws.binaryAll(frame, FRAME_LEN);   // tablet web UI path
  }

  // OBD lines from the OBD task: '#' lines to USB serial, '{...}' JSON to ws.
  char obdLine[OBD_LINE_LEN];
  while (xQueueReceive(obdQueue, obdLine, 0) == pdTRUE) {
    if (obdLine[0] == '#') {
      Serial.println(obdLine);
    } else if (obdLine[0] == '{') {
      ws.textAll(obdLine);
    }
  }
  static uint32_t lastCleanup = 0;
  if (millis() - lastCleanup > 2000) {
    lastCleanup = millis();
    ws.cleanupClients();
  }
  delay(1);
}
