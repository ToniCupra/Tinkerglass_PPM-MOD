// SPDX-License-Identifier: AGPL-3.0-or-later
// GogglesHT_SBUS – ESP32 als Empfänger für das Headtracking des tinkerglass-Mods "ELRS Backpack" (ab 0.2.0)
// und SBUS-Ausgang für den AUX-Port einer EdgeTX-Funke (z. B. RadioMaster TX16S, Trainer "Master/Serial").
//
//   DJI Goggles 3 (tinkerglass, Mod "backpack", Head tracking an)
//     ))) ESP-NOW, Kanal 1, MSP_ELRS_SET_PTR, 50 Hz )))
//   ESP32 (gibt sich als ExpressLRS-TX-Backpack aus)
//     -> SBUS, 16 Kanäle, 100000 Baud 8E2, UART-Pegel (= "inverted SBUS", Ruhe HIGH, 3,3 V)
//     -> RX-Pin von AUX1/AUX2 der TX16S
//
// Protokoll wie im Mod (src/espnow.c, src/msg.c, src/ptr.c, src/main.c):
//  - Beide Seiten nutzen als MAC die UID aus der Bind-Phrase: MD5('-DMY_BINDING_PHRASE="<phrase>"'), erste 6 Bytes,
//    Bit 0 von Byte 0 gelöscht. Die Brille nimmt nur Frames an, deren Absender diese UID ist.
//  - Die Brille sendet nur, solange "der HT-Schalter der Funke" an ist: MSP_ELRS_SET_HEAD_TRACKING (0x030D) mit 1.
//    Das schickt dieser ESP32. Ein Wechsel aus -> an zentriert in der Brille neu (wie bei ExpressLRS).
//  - Nach dem Start fragt die Brille mit MSP_ELRS_REQU_VTX_PKT (0x000B) nach dem Zustand: wir antworten.
//  - SET_PTR (0x0383): Nutzlast pan, roll, tilt als uint16 little endian, CRSF-Werte 191..1792 (= ±180°).
//    CRSF und SBUS haben dieselbe Skala (992 = Mitte), die Werte gehen also direkt in den SBUS-Rahmen.
//
// Benötigt: Arduino-ESP32-Core 3.x (ESP-IDF 5). Noch nicht auf Hardware getestet – siehe README.md.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <MD5Builder.h>

// ------------------------------------------------------------------ Einstellungen
static const char *BIND_PHRASE = "meine-bind-phrase";   // dieselbe Phrase wie im Mod (Web-App > ELRS Backpack)

static const int  SBUS_TX_PIN    = 17;     // an RX des AUX-Ports der Funke, GND an GND
static const bool SBUS_INVERT    = false;  // false: UART-Pegel ("inverted SBUS"), richtig für TX16S AUX1/AUX2.
                                           // true: echtes SBUS (Ruhe LOW), z. B. für "Master/SBUS Module"
static const uint32_t SBUS_PERIOD_MS = 10; // ein Rahmen alle 10 ms
static const int  RECENTER_PIN   = 0;      // Taster gegen GND (GPIO0 = BOOT-Taste auf den meisten Boards), -1 = keiner
static const int  LED_PIN        = 2;      // blinkt bei Empfang, -1 = keine

static const int  CH_PAN = 0, CH_TILT = 1, CH_ROLL = 2;   // SBUS-Kanäle (0 = Kanal 1 = TR1 in EdgeTX)
static const bool INVERT_PAN = false, INVERT_TILT = false, INVERT_ROLL = false;
static const float GAIN = 1.0f;            // 1.0: ±180° = voller Ausschlag. 2.0: ±90° = voller Ausschlag usw.

static const uint32_t FAILSAFE_MS = 1000;  // so lange ohne Paket -> Mitte + Failsafe-Flag (EdgeTX: Trainer verloren)
static const uint32_t STATE_EVERY_MS = 1000; // HT-Zustand regelmäßig wiederholen (falls die Brille neu startet)

// ------------------------------------------------------------------ Konstanten
#define MSP_ELRS_REQU_VTX_PKT      0x000B
#define MSP_ELRS_SET_HEAD_TRACKING 0x030D
#define MSP_ELRS_SET_PTR           0x0383

static const int SBUS_CHANNELS = 16;
static const uint16_t SBUS_MID = 992, SBUS_MIN = 172, SBUS_MAX = 1811;

static uint8_t uid[6];
static const uint8_t BROADCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static volatile uint16_t ch[SBUS_CHANNELS];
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

// CRSF-Wert der Brille (191..1792, 992 = Mitte) -> SBUS-Wert, mit Verstärkung und Richtung
static uint16_t to_sbus(uint16_t v, bool invert) {
  float d = ((int)v - SBUS_MID) * GAIN;
  if (invert) d = -d;
  float s = SBUS_MID + d;
  if (s < SBUS_MIN) s = SBUS_MIN;
  if (s > SBUS_MAX) s = SBUS_MAX;
  return (uint16_t)(s + 0.5f);
}

// ------------------------------------------------------------------ SBUS
// 25 Bytes: 0x0F, 16 Kanäle à 11 Bit (LSB zuerst), Flags, 0x00
static void sbus_frame(uint8_t out[25], const uint16_t *c, bool failsafe) {
  memset(out, 0, 25);
  out[0] = 0x0F;
  uint32_t bits = 0;
  int nbits = 0, pos = 1;
  for (int i = 0; i < SBUS_CHANNELS; i++) {
    bits |= (uint32_t)(c[i] & 0x07FF) << nbits;
    nbits += 11;
    while (nbits >= 8) { out[pos++] = bits & 0xFF; bits >>= 8; nbits -= 8; }
  }
  out[23] = failsafe ? (0x04 | 0x08) : 0x00;   // Bit 2: Frame verloren, Bit 3: Failsafe
  out[24] = 0x00;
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
    ch[CH_PAN]  = to_sbus(pan,  INVERT_PAN);
    ch[CH_TILT] = to_sbus(tilt, INVERT_TILT);
    ch[CH_ROLL] = to_sbus(roll, INVERT_ROLL);
    last_ptr_ms = millis();
    packets++;
  } else if (fn == MSP_ELRS_REQU_VTX_PKT) {
    asked = true;                                            // Antwort im loop(), nicht im WLAN-Callback
  }
}

// ------------------------------------------------------------------ SBUS-Task
static void sbus_task(void *) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    uint16_t c[SBUS_CHANNELS];
    const bool failsafe = millis() - last_ptr_ms > FAILSAFE_MS;
    for (int i = 0; i < SBUS_CHANNELS; i++) c[i] = failsafe ? SBUS_MID : ch[i];
    uint8_t frame[25];
    sbus_frame(frame, c, failsafe);
    Serial1.write(frame, sizeof frame);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(SBUS_PERIOD_MS));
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
  for (int i = 0; i < SBUS_CHANNELS; i++) ch[i] = SBUS_MID;
  if (RECENTER_PIN >= 0) pinMode(RECENTER_PIN, INPUT_PULLUP);
  if (LED_PIN >= 0) pinMode(LED_PIN, OUTPUT);

  // SBUS: 100000 Baud, 8 Datenbits, gerade Parität, 2 Stoppbits. Kein RX-Pin nötig.
  Serial1.begin(100000, SERIAL_8E2, -1, SBUS_TX_PIN, SBUS_INVERT);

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

  xTaskCreatePinnedToCore(sbus_task, "sbus", 4096, nullptr, 5, nullptr, 1);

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
                  ch[CH_PAN], ch[CH_TILT], ch[CH_ROLL],
                  now - last_ptr_ms > FAILSAFE_MS ? "  (Failsafe)" : "");
    last_packets = p;
  }
  delay(5);
}
