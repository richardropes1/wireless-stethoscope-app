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
 * Arduino IDE: ESP32 board package 2.x, 3.x or 4.x, board "ESP32 Dev Module".
 * The OBD discovery code handles the BluetoothSerial API change in
 * core 4.0 (vector<DiscoveryResult> + BTStatus) as well as the older
 * BTScanResults API in 2.x/3.x, so any of those cores compiles it.
 * Extra libraries (Library Manager):
 *   - ESPAsyncWebServer (by me-no-dev)
 *   - AsyncTCP (by me-no-dev)
 * Match the major version to your ESP32 core: core 3.x -> ESPAsyncWebServer
 * 3.x and AsyncTCP 3.x; core 2.x -> ESPAsyncWebServer 1.2.x and AsyncTCP 1.1.x.
 * BluetoothSerial is part of the ESP32 core — no extra library needed.
 *
 * Partition scheme: the firmware is ~1.7 MB (Wi-Fi + Bluetooth +
 * web server + embedded web UI), which does NOT fit the default
 * 1.25 MB app partition. In the Arduino IDE pick Tools > Partition
 * Scheme > "Huge APP (3MB No OTA/1MB SPIFFS)" before uploading.
 * (PlatformIO: board_build.partitions = huge_app.csv — see
 * platformio.ini next to this sketch.)
 * To pair the dongle: plug the Vgate iCar2 into the car's OBD port and
 * switch the ignition on; the bridge finds it by name and pairs itself.
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <ESPAsyncWebServer.h>
#include <BluetoothSerial.h>
#include "web_ui.h"  // embedded web UI, manifest, icon (PROGMEM)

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

// Find the dongle by Bluetooth name (substring match) and connect.
// The BluetoothSerial discovery API changed in core 4.0:
//   core 2.x / 3.x: discover() returns BTScanResults*,
//                   connect(String) returns bool
//   core 4.x:       discover() returns vector<DiscoveryResult>,
//                   connect(BTAddress) returns BTStatus
//                   (bool-convertible in an if condition, not on assignment)
static bool obdFindDongle() {
  SerialBT.setPin("1234");
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  auto results = SerialBT.discover(8000);
  for (auto &dev : results) {
    String upper = dev.name;
    upper.toUpperCase();
    bool match = false;
    for (auto n : OBD_NAMES) {
      String needle = n;
      needle.toUpperCase();
      if (upper.indexOf(needle) >= 0) { match = true; break; }
    }
    if (match && SerialBT.connect(dev.address)) return true;
  }
  return false;
#else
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
  if (dongleName.length() == 0) return false;
  if (SerialBT.connect(dongleName)) return true;
  return false;
#endif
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
      if (!obdFindDongle()) {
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
