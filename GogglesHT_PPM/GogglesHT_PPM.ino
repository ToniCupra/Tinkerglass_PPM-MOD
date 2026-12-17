// GogglesHT_PPM – ESP32 als Empfänger für das Headtracking des tinkerglass-Mods "ELRS Backpack" (ab 0.2.0)
// SPDX-License-Identifier: AGPL-3.0-or-later
// und PPM-Ausgang für die Trainerbuchse einer EdgeTX-Funke (z. B. RadioMaster TX16S).
//
//   DJI Goggles 3 (tinkerglass, Mod "backpack", Head tracking an)
//     ))) ESP-NOW, Kanal 1, MSP_ELRS_SET_PTR, 50 Hz )))
//   ESP32 (gibt sich als ExpressLRS-TX-Backpack aus)
//     -> PPM, 8 Kanäle, 22,5 ms  ->  3,5-mm-Mono-Klinke  ->  Trainerbuchse
//
// Protokoll wie im Mod (src/espnow.c, src/msg.c, src/ptr.c, src/main.c):
//  - Beide Seiten nutzen als MAC die UID aus der Bind-Phrase: MD5('-DMY_BINDING_PHRASE="<phrase>"'), erste 6 Bytes,
//    Bit 0 von Byte 0 gelöscht. Die Brille nimmt nur Frames an, deren Absender diese UID ist.
//  - Die Brille sendet nur, solange "der HT-Schalter der Funke" an ist: MSP_ELRS_SET_HEAD_TRACKING (0x030D) mit 1.
//    Das schickt dieser ESP32. Ein Wechsel aus -> an zentriert in der Brille neu (wie bei ExpressLRS).
//  - Nach dem Start fragt die Brille mit MSP_ELRS_REQU_VTX_PKT (0x000B) nach dem Zustand: wir antworten.
//  - SET_PTR (0x0383): Nutzlast pan, roll, tilt als uint16 little endian, CRSF-Werte 191..1792 (= ±180°).
//
// Benötigt: Arduino-ESP32-Core 3.x (ESP-IDF 5). Getestet nur auf dem Papier – siehe Hinweise in README.md.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <MD5Builder.h>

// ------------------------------------------------------------------ Einstellungen
static const char *BIND_PHRASE = "meine-bind-phrase";   // dieselbe Phrase wie im Mod (Web-App > ELRS Backpack)

static const int  PPM_PIN        = 25;     // an die Spitze (Tip) der Klinke, GND an die Hülse (Sleeve)
static const bool PPM_INVERT     = false;  // false: 300-µs-Pulse HIGH, Ruhe LOW. true: umgekehrt
static const int  RECENTER_PIN   = 0;      // Taster gegen GND (GPIO0 = BOOT-Taste auf den meisten Boards), -1 = keiner
static const int  LED_PIN        = 2;      // blinkt bei Empfang, -1 = keine

static const int  CH_PAN = 0, CH_TILT = 1, CH_ROLL = 2;   // PPM-Kanäle (0 = Kanal 1 = TR1 in EdgeTX)
static const bool INVERT_PAN = false, INVERT_TILT = false, INVERT_ROLL = false;
static const float GAIN = 1.0f;            // 1.0: ±180° = ±500 µs. 2.0: ±90° = ±500 µs usw.

static const uint32_t FAILSAFE_MS = 1000;  // so lange ohne Paket -> alle Achsen auf Mitte
static const uint32_t STATE_EVERY_MS = 1000; // HT-Zustand regelmäßig wiederholen (falls die Brille neu startet)

// ------------------------------------------------------------------ Konstanten
#define MSP_ELRS_REQU_VTX_PKT      0x000B
#define MSP_ELRS_SET_HEAD_TRACKING 0x030D
#define MSP_ELRS_SET_PTR           0x0383

static const int PPM_CHANNELS = 8;
static const uint16_t PPM_FRAME_US = 22500, PPM_PULSE_US = 300;

static uint8_t uid[6];
static const uint8_t BROADCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static volatile uint16_t ch_us[PPM_CHANNELS];
static volatile uint32_t last_ptr_ms = 0;
static volatile bool     asked = false;   // Brille hat nach dem Zustand gefragt
static volatile uint32_t packets = 0;

// ------------------------------------------------------------------ MSP v2
static uint8_t crc8_d5(const uint8_t *p, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= p[i];
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1);
  }
  return c;
}

static size_t msp_command(uint8_t *out, uint16_t function, const uint8_t *payload, size_t n) {
  out[0] = '$'; out[1] = 'X'; out[2] = '<'; out[3] = 0;
  out[4] = function & 0xff; out[5] = function >> 8;
  out[6] = n & 0xff;        out[7] = n >> 8;
  memcpy(out + 8, payload, n);
  out[8 + n] = crc8_d5(out + 3, 5 + n);
  return 9 + n;
}

static void send_ht_state(bool on) {
  uint8_t buf[16], v = on ? 1 : 0;
  const size_t n = msp_command(buf, MSP_ELRS_SET_HEAD_TRACKING, &v, 1);
  esp_now_send(BROADCAST, buf, n);
}

// CRSF 191..1792 -> 1000..2000 µs (wie EdgeTX/ExpressLRS: 992 = Mitte, 5/8 µs pro Schritt)
static uint16_t crsf_to_us(uint16_t v, bool invert) {
  float d = ((int)v - 992) * 0.625f * GAIN;
  if (invert) d = -d;
  float us = 1500.0f + d;
  if (us < 988) us = 988;
  if (us > 2012) us = 2012;
  return (uint16_t)us;
}

// ------------------------------------------------------------------ ESP-NOW
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
  if (memcmp(info->src_addr, uid, 6) != 0) return;          // nur Geräte mit unserer Bind-Phrase
  // Ein ESP-NOW-Paket enthält genau ein MSP-v2-Paket
  if (len < 9 || d[0] != '$' || d[1] != 'X' || d[2] != '<') return;
  const uint16_t fn = d[4] | d[5] << 8, size = d[6] | d[7] << 8;
  if (len < 9 + size || crc8_d5(d + 3, 5 + size) != d[8 + size]) return;
  const uint8_t *p = d + 8;
  if (fn == MSP_ELRS_SET_PTR && size >= 6) {
    const uint16_t pan = p[0] | p[1] << 8, roll = p[2] | p[3] << 8, tilt = p[4] | p[5] << 8;
    ch_us[CH_PAN]  = crsf_to_us(pan,  INVERT_PAN);
    ch_us[CH_TILT] = crsf_to_us(tilt, INVERT_TILT);
    ch_us[CH_ROLL] = crsf_to_us(roll, INVERT_ROLL);
    last_ptr_ms = millis();
    packets++;
  } else if (fn == MSP_ELRS_REQU_VTX_PKT) {
    asked = true;                                            // Antwort im loop(), nicht im WLAN-Callback
  }
}

// ------------------------------------------------------------------ PPM über RMT (1 Tick = 1 µs)
static void ppm_task(void *) {
  rmt_data_t frame[PPM_CHANNELS + 1];
  const uint8_t pulse = PPM_INVERT ? 0 : 1, rest = pulse ^ 1;
  for (;;) {
    uint32_t used = 0;
    const bool failsafe = millis() - last_ptr_ms > FAILSAFE_MS;
    for (int i = 0; i < PPM_CHANNELS; i++) {
      const uint16_t us = failsafe ? 1500 : ch_us[i];
      frame[i].level0 = pulse; frame[i].duration0 = PPM_PULSE_US;
      frame[i].level1 = rest;  frame[i].duration1 = us - PPM_PULSE_US;
      used += us;
    }
    // Sync-Pause: Rest des Rahmens (mindestens 4 ms)
    uint32_t sync = PPM_FRAME_US > used + 4000 ? PPM_FRAME_US - used : 4000;
    frame[PPM_CHANNELS].level0 = pulse; frame[PPM_CHANNELS].duration0 = PPM_PULSE_US;
    frame[PPM_CHANNELS].level1 = rest;  frame[PPM_CHANNELS].duration1 = sync - PPM_PULSE_US;
    rmtWrite(PPM_PIN, frame, PPM_CHANNELS + 1, RMT_WAIT_FOR_EVER);   // blockiert ~22,5 ms
  }
}

// ------------------------------------------------------------------ Setup / Loop
static void make_uid(const char *phrase, uint8_t out[6]) {
  MD5Builder md5;
  md5.begin();
  String s = String("-DMY_BINDING_PHRASE=\"") + phrase + "\"";
  md5.add(s);
  md5.calculate();
  uint8_t sum[16];
  md5.getBytes(sum);
  memcpy(out, sum, 6);
  out[0] &= ~1;   // Unicast-Adresse
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < PPM_CHANNELS; i++) ch_us[i] = 1500;
  if (RECENTER_PIN >= 0) pinMode(RECENTER_PIN, INPUT_PULLUP);
  if (LED_PIN >= 0) pinMode(LED_PIN, OUTPUT);

  make_uid(BIND_PHRASE, uid);
  Serial.printf("UID/MAC: %02x:%02x:%02x:%02x:%02x:%02x\n", uid[0], uid[1], uid[2], uid[3], uid[4], uid[5]);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_mac(WIFI_IF_STA, uid);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);   // die Brille hält Kanal 1 (2412 MHz)
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init fehlgeschlagen"); ESP.restart(); }
  esp_now_register_recv_cb(on_recv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = 1;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  if (!rmtInit(PPM_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000)) Serial.println("RMT init fehlgeschlagen");
  if (PPM_INVERT) rmtSetEOT(PPM_PIN, HIGH);
  xTaskCreatePinnedToCore(ppm_task, "ppm", 4096, nullptr, 5, nullptr, 1);

  send_ht_state(true);
  Serial.println("Bereit: HT an, warte auf die Brille");
}

void loop() {
  static uint32_t state_at = 0, log_at = 0, last_packets = 0;
  static bool btn_was = false;
  const uint32_t now = millis();

  if (asked || now - state_at >= STATE_EVERY_MS) {
    asked = false;
    state_at = now;
    send_ht_state(true);
  }

  // Zentrieren: HT kurz aus und wieder an -> die Brille nimmt die aktuelle Blickrichtung als Mitte
  if (RECENTER_PIN >= 0) {
    const bool btn = digitalRead(RECENTER_PIN) == LOW;
    if (btn && !btn_was) {
      send_ht_state(false);
      delay(100);              // die Brille prüft alle 20 ms
      send_ht_state(false);
      delay(100);
      send_ht_state(true);
      state_at = millis();
      Serial.println("Zentriert");
    }
    btn_was = btn;
  }

  if (LED_PIN >= 0) digitalWrite(LED_PIN, (now - last_ptr_ms < 100) && ((now / 100) & 1));

  if (now - log_at >= 1000) {
    log_at = now;
    const uint32_t p = packets;
    Serial.printf("%u Pakete/s  pan %u  tilt %u  roll %u%s\n", (unsigned)(p - last_packets),
                  ch_us[CH_PAN], ch_us[CH_TILT], ch_us[CH_ROLL],
                  now - last_ptr_ms > FAILSAFE_MS ? "  (Failsafe: Mitte)" : "");
    last_packets = p;
  }
  delay(5);
}
