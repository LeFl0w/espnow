// ATOM Echo #2: play audio streamed over ESP-NOW.
#include <M5Unified.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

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

static constexpr size_t PREBUFFER = 2;    // about 30 ms of delay
static constexpr uint8_t SPK_VOLUME = 120;  // 0-255
static constexpr int VOICE_GAIN = 2;        // digital boost, 1 = none
static constexpr float NOISE_GATE = 250;    // raise if hiss remains, lower if words get cut
static QueueHandle_t packets = nullptr;
static volatile uint32_t lastRx = 0;
static int16_t out[3][PKT_SAMPLES];

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onRecv(const esp_now_recv_info_t *, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *, const uint8_t *data, int len) {
#endif
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != MAGIC || p.count > PKT_SAMPLES) return;

  static int32_t lastSeq = -1;
  if (p.seq == lastSeq) return;           // duplicate from a retry
  lastSeq = p.seq;
  lastRx = millis();
  xQueueSend(packets, &p, 0);             // dropped if the queue is full
}

int16_t fromMulaw(uint8_t u) {
  u = ~u;
  int v = (((u & 0x0F) << 3) + 132) << ((u >> 4) & 0x07);
  return (u & 0x80) ? (132 - v) : (v - 132);
}

// Background noise filter: high-pass (hum, rumble) + soft noise gate (hiss in pauses).
float denoise(float x) {
  static float lastX = 0, hp = 0, env = 0, gain = 0.1f;
  hp = 0.943f * (hp + x - lastX);           // high-pass, about 150 Hz
  lastX = x;
  env = max(fabsf(hp), env * 0.999f);       // signal level, slow fall
  float target = env > NOISE_GATE ? 1.0f : 0.1f;
  gain += (target - gain) * (target > gain ? 0.02f : 0.001f);  // open fast, close slowly
  return hp * gain;
}

void fail(const char *msg) {
  while (true) { Serial.println(msg); delay(1000); }
}

void setup() {
  auto cfg = M5.config();
  cfg.fallback_board = m5::board_t::board_M5AtomEcho;
  M5.begin(cfg);
  Serial.begin(115200);
  rgbLedWrite(27, 0, 0, 0);   // onboard RGB LED (G27) off

  packets = xQueueCreate(24, sizeof(Packet));
  if (!packets) fail("Out of memory");

  auto spk = M5.Speaker.config();
  spk.pin_bck = 19;
  spk.pin_ws = 33;
  spk.pin_data_out = 22;
  spk.i2s_port = I2S_NUM_0;
  M5.Speaker.config(spk);
  M5.Speaker.begin();
  M5.Speaker.setVolume(SPK_VOLUME);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(WIFI_CH, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (esp_now_init() != ESP_OK) fail("ESP-NOW init failed");
  esp_now_register_recv_cb(onRecv);

  uint8_t mac[6] = {};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("Player MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  M5.Speaker.tone(2000, 150);
}

void loop() {
  static bool streaming = false;
  static uint32_t n = 0;
  size_t waiting = uxQueueMessagesWaiting(packets);

  // Collect a few packets first to smooth out radio jitter.
  if (!streaming) {
    if (waiting >= PREBUFFER || (waiting && millis() - lastRx > 100)) streaming = true;
    else { delay(2); return; }
  }

  while (M5.Speaker.isPlaying(0) == 2) { delay(1); }   // both slots busy

  Packet p;
  if (xQueueReceive(packets, &p, pdMS_TO_TICKS(30)) != pdTRUE) {
    streaming = false;                                 // ran dry
    return;
  }
  int16_t *dst = out[n++ % 3];
  for (size_t i = 0; i < p.count; ++i) dst[i] = constrain((int)(denoise(fromMulaw(p.data[i])) * VOICE_GAIN), -32768, 32767);
  M5.Speaker.playRaw(dst, p.count, RATE, false, 1, 0);
}