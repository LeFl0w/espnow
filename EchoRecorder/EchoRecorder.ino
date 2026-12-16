// ATOM Echo #1: streams the mic over ESP-NOW from power-on.
#include <M5Unified.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

// Broadcast works as is. For ACKs and retries, put the player's MAC here.
uint8_t peerMac[6] = {0xC8, 0x85, 0x41, 0x67, 0xB1, 0x0c};

// --- Protocol: must match the other board ---
static constexpr uint8_t  WIFI_CH = 1;
static constexpr uint32_t MAGIC = 0x4F484346;
static constexpr uint32_t RATE = 16000;
static constexpr size_t   PKT_SAMPLES = 232;        // 14.5 ms per packet
struct Packet {
  uint32_t magic;
  uint16_t seq, count;
  uint8_t  data[PKT_SAMPLES];                       // 8-bit mu-law
};
// --------------------------------------------

static int16_t buf[4][PKT_SAMPLES];
static volatile bool sendDone = true;
static volatile bool sendOk = false;
static uint16_t seq = 0;
static unsigned failed = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void onSent(const esp_now_send_info_t *, esp_now_send_status_t status) {
#else
void onSent(const uint8_t *, esp_now_send_status_t status) {
#endif
  sendOk = (status == ESP_NOW_SEND_SUCCESS);
  sendDone = true;
}

void fail(const char *msg) {
  while (true) { Serial.println(msg); delay(1000); }
}

uint8_t toMulaw(int16_t sample) {
  int v = sample;
  uint8_t sign = 0;
  if (v < 0) { v = -v; sign = 0x80; }
  if (v > 32635) v = 32635;
  v += 132;
  int exp = 7;
  for (int mask = 0x4000; !(v & mask) && exp > 0; mask >>= 1) --exp;
  return ~(sign | (exp << 4) | ((v >> (exp + 3)) & 0x0F));
}

// One quick retry only: late audio is worse than a tiny gap.
void sendAudio(const int16_t *samples) {
  Packet p = {};
  p.magic = MAGIC;
  p.seq = seq++;
  p.count = PKT_SAMPLES;
  for (size_t i = 0; i < PKT_SAMPLES; ++i) p.data[i] = toMulaw(samples[i]);

  for (int attempt = 0; attempt < 2; ++attempt) {
    sendDone = false;
    if (esp_now_send(peerMac, (const uint8_t *)&p, sizeof(p)) == ESP_OK) {
      uint32_t t = millis();
      while (!sendDone && millis() - t < 8) { delay(1); }
      if (sendDone && sendOk) return;
    }
  }
  ++failed;
}

void setup() {
  auto cfg = M5.config();
  cfg.fallback_board = m5::board_t::board_M5AtomEcho;
  M5.begin(cfg);
  Serial.begin(115200);

  M5.Speaker.end();   // shares GPIO33 with the mic
  auto mic = M5.Mic.config();
  mic.pin_bck = -1;
  mic.pin_ws = 33;
  mic.pin_data_in = 23;
  mic.i2s_port = I2S_NUM_0;
  M5.Mic.config(mic);
  M5.Mic.begin();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(WIFI_CH, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (esp_now_init() != ESP_OK) fail("ESP-NOW init failed");
  esp_now_register_send_cb(onSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, peerMac, 6);
  peer.channel = WIFI_CH;
  if (esp_now_add_peer(&peer) != ESP_OK) fail("Add peer failed");
  Serial.println("Recorder ready");
  rgbLedWrite(27, 0, 0, 40);   // onboard RGB LED (G27): deep blue = mic live
}

void loop() {
  static uint32_t n = 0;          // buffers handed to the mic
  static uint32_t lastReport = 0;

  // record() waits for a free slot, so buffer n-2 is complete on return.
  if (M5.Mic.record(buf[n % 4], PKT_SAMPLES, RATE)) {
    if (n >= 2) sendAudio(buf[(n - 2) % 4]);
    ++n;
  } else {
    delay(1);
  }

  if (millis() - lastReport >= 5000) {
    lastReport = millis();
    Serial.printf("Streaming, %u packets failed\n", failed);
    failed = 0;
  }
}