/*
 * Wireless Stethoscope — USB bridge firmware
 *
 * Board: ESP32-WROOM-32U DevKit (the one with the external antenna).
 * Receives the pods' ESP-NOW broadcast packets and forwards them to the
 * laptop over USB serial at 921600 baud, in this frame format:
 *
 *     0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
 *
 * The pods' own packets carry no sequence number, so the bridge adds one
 * per pod (used by the app to count dropouts). Prints "BRIDGE READY" on
 * startup so the app's auto-detect can find it.
 *
 * Arduino IDE: ESP32 board package 2.x or 3.x, board "ESP32 Dev Module".
 * No extra libraries needed.
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

#define FRAME_LEN 204   // magic(2) + pod(1) + seq(1) + 200 samples
#define QUEUE_DEPTH 48  // frames of buffering to the laptop

static QueueHandle_t txQueue;
static uint8_t seqNo[5] = {0, 0, 0, 0, 0};  // per-pod sequence counters
static uint32_t rxCount = 0;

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

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(921600);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);  // same channel as pods
  esp_wifi_set_ps(WIFI_PS_NONE);                   // no power-save latency

  if (esp_now_init() != ESP_OK) {
    Serial.println("BRIDGE ERROR: ESP-NOW init failed");
    while (true) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(200);
    }
  }
  txQueue = xQueueCreate(QUEUE_DEPTH, FRAME_LEN);
  esp_now_register_recv_cb(onReceive);

  Serial.println("BRIDGE READY");
}

void loop() {
  uint8_t frame[FRAME_LEN];
  while (xQueueReceive(txQueue, frame, 0) == pdTRUE) {
    Serial.write(frame, FRAME_LEN);
  }
  delay(1);
}
