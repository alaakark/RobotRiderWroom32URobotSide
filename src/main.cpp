// ============================== ROBOT (ESP32) ==============================
// Roles: Discover + Pair/Unpair + MAC_RES + DATA_REQ (RBAT,RWIFI,RLORA+GPS) + CMD_ACK
// + ESP-NOW audio sink (AUDIO_FRAME -> PCM5102 I2S with volume + adaptive anti-howl
//   filters + PLC + de-emphasis)
//
// HW:
//   LoRa (SX1278): MISO=19, MOSI=23, SCK=18, NSS=4, RESET=14, DIO0=34
//   ADS1115 (I2C): SDA=21, SCL=22, ADDR -> VCC (0x49)
//   GPS (TinyGPSPlus): Serial2, RX=16 (from GPS TX), TX=17 (to GPS RX), 38400 baud
//   PCM5102 (I2S DAC): DIN=GPIO27, BCK=GPIO26, LCK=GPIO33
//   OLED (SSD1306 128x64 I2C @0x3C): SDA=21, SCL=22
//   Buzzer: GPIO15 (active-LOW)
//
// Frame: A5 5A | TYPE | LEN_LE | PAY | CRC16-CCITT_LE over [TYPE..LEN..PAY]
// ===========================================================================

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <string.h>
#include <EEPROM.h>
#include "mbedtls/sha256.h"
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <TinyGPSPlus.h>
#include <esp_wifi_types.h>   // wifi_promiscuous_pkt_t
#include <driver/i2s.h>       // I2S for PCM5102
#include <math.h>

/* ================= OLED + Logo (128x64 I2C 0x3C) ================= */
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "bh_logo.h"          // provides BH_LOGO[], BH_LOGO_W, BH_LOGO_H

static constexpr int  OLED_W = 128;
static constexpr int  OLED_H = 64;
static constexpr uint8_t OLED_ADDR = 0x3C;
static Adafruit_SSD1306 g_oled(OLED_W, OLED_H, &Wire, -1);
static bool g_oled_ok = false;

// Two-state cycle: show logo 5s, battery 5s
enum class OledScreen : uint8_t { Logo, Batt };
static OledScreen g_oled_screen = OledScreen::Logo;
static uint32_t g_oled_since_ms = 0;

/* Forward decl so OLED can read battery without reordering the original logic */
static int read_battery_percent();

/* ======================================================================================
 *                                  BUZZER CONFIG / DRIVER
 * ====================================================================================*/
#define BZ_EN_STARTUP             1
#define BZ_EN_DISCOVER            1
#define BZ_EN_PAIR_OK             1
#define BZ_EN_PAIR_FAIL           0
#define BZ_EN_CMD_ACK             1
#define BZ_EN_LINK_DOWN           1
#define BZ_EN_LINK_UP             1
#define BZ_EN_LOW_BATT            1

// Low battery reminder
#define BUZZ_LOW_BATT_PCT   10
#define BUZZ_LOW_BATT_MS    15000UL

struct BuzzItem{ const uint16_t* seq; uint8_t len; };
#define BZLEN(x) (uint8_t)(sizeof(x)/sizeof((x)[0]))

// Patterns (ms): ON,OFF,ON,OFF,... — only the ones we use
static const uint16_t
  BZ_STARTUP[]       ={60,40,  90,60},
  BZ_DISCOVER[]      ={25,25},
  BZ_PAIR_OK[]       ={80,50,  130,50},
  BZ_PAIR_FAIL[]     ={200,200},
  BZ_ACTIVE_SWITCH[] ={60,60,  60,180},
  BZ_ACK_OK[]        ={45,55},
  BZ_MIC_ON[]        ={35,40},
  BZ_LINK_DOWN[]     ={180,180},
  BZ_LINK_UP[]       ={90,60},
  BZ_LOW_BATT[]      ={120,120, 120,200};

static constexpr int  BUZZ_PIN = 15;           // active-LOW buzzer pin
static inline void buzz_hw(bool on){ digitalWrite(BUZZ_PIN, on ? LOW : HIGH); }

// Simple ring queue + state machine
static BuzzItem buzzQ[10];
static uint8_t  bq_head=0, bq_tail=0;
static bool     bz_active = false;
static const uint16_t* bz_seq = nullptr;
static uint8_t  bz_len = 0, bz_idx = 0;
static uint32_t bz_deadline = 0;

static uint8_t   g_rbat_last = 100;      // last robot battery % (for low-batt)
static uint32_t  g_low_batt_last_ms = 0;

static bool buzz_enqueue(const uint16_t* seq, uint8_t len){
  uint8_t cap = (uint8_t)(sizeof(buzzQ)/sizeof(buzzQ[0]));
  uint8_t nxt = (uint8_t)((bq_head + 1) % cap);
  if (nxt == bq_tail) return false;        // queue full → drop
  buzzQ[bq_head].seq = seq; buzzQ[bq_head].len = len;
  bq_head = nxt; return true;
}
static void buzz_init(){
  pinMode(BUZZ_PIN, OUTPUT);
  buzz_hw(false);
  bz_active = false; bz_seq=nullptr; bz_len=0; bz_idx=0; bz_deadline=0;
}
static void buzz_start_next(uint32_t now){
  if (bq_tail == bq_head){ bz_active=false; bz_seq=nullptr; bz_len=0; bz_idx=0; buzz_hw(false); return; }
  bz_active = true;
  bz_seq = buzzQ[bq_tail].seq; bz_len = buzzQ[bq_tail].len;
  bq_tail = (uint8_t)((bq_tail + 1) % (uint8_t)(sizeof(buzzQ)/sizeof(buzzQ[0])));
  bz_idx = 0; buzz_hw(true); bz_deadline = now + bz_seq[0];
}
static void buzz_tick(uint32_t now){
  if (!bz_active){ if (bq_tail != bq_head) buzz_start_next(now); return; }
  if ((int32_t)(now - bz_deadline) < 0) return;
  bz_idx++;
  if (bz_idx >= bz_len){ buzz_hw(false); bz_active=false; if (bq_tail != bq_head) buzz_start_next(now); return; }
  bool on = (bz_idx % 2 == 0);           // even indices are ON
  buzz_hw(on);
  bz_deadline = now + bz_seq[bz_idx];
}
static inline void buzz_check_low_batt(uint32_t now){
#if BZ_EN_LOW_BATT
  if (g_rbat_last <= BUZZ_LOW_BATT_PCT){
    if ((uint32_t)(now - g_low_batt_last_ms) >= BUZZ_LOW_BATT_MS){
      buzz_enqueue(BZ_LOW_BATT, BZLEN(BZ_LOW_BATT));
      g_low_batt_last_ms = now;
    }
  }
#else
  (void)now; // silenced
#endif
}

/* ===================== LoRa / GPS / ADS pins & params ==================== */
static constexpr int  LORA_SCK=18, LORA_MISO=19, LORA_MOSI=23, LORA_SS=4, LORA_RST=14, LORA_DIO0=34;
static constexpr long LORA_FREQ_HZ=433E6, LORA_BW_HZ=250E3;
static constexpr uint8_t LORA_SF=7, LORA_CR=5, LORA_SYNC=0x12;
static constexpr uint16_t LORA_PREAMBLE=6;

static constexpr int I2C_SDA=21, I2C_SCL=22;
static constexpr uint8_t ADS_ADDR=0x49; // ADDR -> VCC

static constexpr int GPS_RX=16; // ESP32 RX2 (connect to GPS TX)
static constexpr int GPS_TX=17; // ESP32 TX2 (connect to GPS RX)
static constexpr uint32_t GPS_BAUD=38400;

/* ========================= Motor driver (BTS7960) ========================= */
static constexpr int RPWM_PIN = 25;
static constexpr int LPWM_PIN = 32;
static constexpr int R_EN_PIN = 12;
static constexpr int L_EN_PIN = 13;

// LEDC PWM: 20 kHz (inaudible) @ 11-bit (0..2047)
static constexpr uint32_t PWM_FREQ_HZ   = 10000;
static constexpr uint8_t  PWM_RES_BITS  = 11;
static constexpr uint32_t PWM_MAX       = (1u << PWM_RES_BITS) - 1;
static constexpr uint8_t  CH_RPWM       = 0;
static constexpr uint8_t  CH_LPWM       = 1;

/* =========================== Protocol types =============================== */
static constexpr uint8_t SOF0=0xA5, SOF1=0x5A;

/* Core UI / data (0x0x) */
static constexpr uint8_t SET_MODE   = 0x00;
static constexpr uint8_t DATA       = 0x01;
static constexpr uint8_t BDATA      = 0x02;
static constexpr uint8_t RDATA      = 0x03;
static constexpr uint8_t RDATA_REQ  = 0x04;
static constexpr uint8_t RDATA_RES  = 0x05;

/* Screen ID handshake (0x1x) */
static constexpr uint8_t REQ_SCREEN_ID = 0x10;
static constexpr uint8_t SCREEN_ID     = 0x11;

/* Discovery / pairing / control (0x2x) */
static constexpr uint8_t DISCOVER_REQ = 0x20;
static constexpr uint8_t FOUND_RESP   = 0x21;
static constexpr uint8_t PAIR_REQ     = 0x22;
static constexpr uint8_t PAIR_OK      = 0x23;
static constexpr uint8_t PAIR_FAIL    = 0x24;
static constexpr uint8_t UNPAIR_REQ   = 0x25;
static constexpr uint8_t SEARCH_DONE  = 0x26;

/* MAC exchange (0x3x) */
static constexpr uint8_t MAC_REQ      = 0x30;
static constexpr uint8_t MAC_RES      = 0x31;

/* Commands (0x4x) */
static constexpr uint8_t MOTOR_START_CMD = 0x40; // Bridge→Robot: [SID][u16 hpm]
static constexpr uint8_t MOTOR_STOP_CMD  = 0x41; // Bridge→Robot: [SID] (optional [u16=0])
static constexpr uint8_t CMD_ACK         = 0x42; // Robot→Bridge: [u16 nameBytes][name16]

/* Audio (0x5x) */
static constexpr uint8_t AUDIO_FRAME    = 0x50; // Bridge→Robot (ESP-NOW): [u16 seq][u8 sr_kHz][u8 ch][N μ-law]
static constexpr uint8_t KEEP_ALIVE     = 0x51; // Bridge→Robot (ESP-NOW)

/* ================= Identity (name + password hash) ======================== */
static const char* ROBOT_NAME="RobotRider_001";
static const char* ROBOT_PASSWORD="1234";
static uint8_t     g_pwd_hash[32]={0};

static uint8_t  g_name16[64];       // UTF-16LE robot name
static uint16_t g_name16_len=0;

/* ===================== Pairing lock (SID gate) ============================ */
static bool     g_paired=false;
static uint8_t  g_paired_sid[64]={0};
static uint16_t g_paired_sid_len=0;

/* ================= ESP-NOW (whitelist bridge MAC) ======================== */
static uint8_t  g_bridge_mac[6]={0};
static bool     g_bridge_peer_set=false;
static bool     g_espnow_inited=false;
static uint8_t  g_wifi_channel=0;
static constexpr uint8_t DEFAULT_ROBOT_ESPNOW_CH=6;
static constexpr bool kRestoreEspNowOnBoot = true;    // set false to always wait for MAC_REQ

/* ======================== Peripherals & Instances ========================= */
Adafruit_ADS1115 ads;
TinyGPSPlus      gps;

/* ======================= Discover jitter control ========================== */
static constexpr uint32_t JITTER_MIN_MS=50, JITTER_MAX_MS=4500, RESP_COOLDOWN_MS=1200;
static volatile bool     g_resp_pending=false;
static volatile uint32_t g_resp_due_ms=0;
static uint32_t          g_last_resp_ms=0;

// ---- Pairing persistence (SID + bridge MAC + channel) ----
static constexpr size_t  EEPROM_SIZE  = 128;
static constexpr int     EEPROM_BASE  = 0;
static constexpr uint32_t PP_MAGIC    = 0x50414952;   // 'PAIR'
static constexpr uint8_t  PP_VER      = 1;

// Bridge liveness + link-state
static uint32_t s_last_bridge_seen_ms = 0;
static constexpr uint32_t BRIDGE_LOST_MS = 5000; // 5s without any contact -> become discoverable
static bool      s_link_up = false;              // transitions drive LINK_UP/DOWN buzz

static inline bool paired_but_lonely() {
  return g_paired && (uint32_t)(millis() - s_last_bridge_seen_ms) > BRIDGE_LOST_MS;
}

static void bridge_seen() {
  s_last_bridge_seen_ms = millis();
  if (!s_link_up) {
    s_link_up = true;
#if BZ_EN_LINK_UP
    buzz_enqueue(BZ_LINK_UP, BZLEN(BZ_LINK_UP));
#endif
  }
}

/* =============================== Helpers ================================= */
static inline void     wr16(uint8_t* p, uint16_t v){ p[0]=(uint8_t)(v&0xFF); p[1]=(uint8_t)(v>>8); }
static inline uint16_t rd16(const uint8_t* p){ return (uint16_t)p[0] | ((uint16_t)p[1]<<8); }

static uint16_t crc16_ccitt(const uint8_t* d, size_t n){
  uint16_t c=0xFFFF;
  while(n--){ c^=(uint16_t)(*d++)<<8; for(int i=0;i<8;i++) c=(c&0x8000)?(uint16_t)((c<<1)^0x1021):(uint16_t)(c<<1); }
  return c;
}

static void sha256_bytes(const uint8_t* data, size_t len, uint8_t out32[32]){
  mbedtls_sha256_context ctx; mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx,0); mbedtls_sha256_update(&ctx,data,len); mbedtls_sha256_finish(&ctx,out32); mbedtls_sha256_free(&ctx);
}

static uint16_t ascii_to_utf16le(const char* s, uint8_t* out, uint16_t out_max_bytes){
  uint16_t u=0; if(!s) return 0;
  while(*s && (u+2)<=out_max_bytes){ out[u++]=(uint8_t)(*s++); out[u++]=0; }
  return u;
}
static bool utf16_equals_robot_name(const uint8_t* name16, uint16_t nameBytes){
  if (nameBytes!=g_name16_len) return false;
  if(!nameBytes) return g_name16_len==0;
  return memcmp(name16,g_name16,nameBytes)==0;
}

struct __attribute__((packed)) PairPersist {
  uint32_t magic;          // PP_MAGIC
  uint8_t  ver;            // PP_VER
  uint8_t  reserved;       // keep 0
  uint16_t sid_len;        // UTF-16LE bytes
  uint8_t  sid[64];        // learned Screen ID
  uint8_t  bridge_mac[6];  // last bridge STA MAC (ESP-NOW)
  uint8_t  wifi_ch;        // last Wi-Fi channel (from MAC_REQ), 0=unknown
  uint8_t  _pad;           // align
  uint16_t crc;            // CRC16-CCITT over everything above
};
static_assert(sizeof(PairPersist) <= EEPROM_SIZE, "Increase EEPROM_SIZE");

static inline void pair_eeprom_begin(){ EEPROM.begin(EEPROM_SIZE); }

static void pair_save_to_eeprom(){
  PairPersist blob{};
  blob.magic   = PP_MAGIC;
  blob.ver     = PP_VER;
  blob.sid_len = (g_paired_sid_len > sizeof(blob.sid)) ? (uint16_t)sizeof(blob.sid) : g_paired_sid_len;
  if (blob.sid_len) memcpy(blob.sid, g_paired_sid, blob.sid_len);
  memcpy(blob.bridge_mac, g_bridge_mac, 6);
  blob.wifi_ch = g_wifi_channel;

  const size_t crc_len = sizeof(blob) - sizeof(blob.crc);
  blob.crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(&blob), crc_len);

  const uint8_t* p = reinterpret_cast<const uint8_t*>(&blob);
  for (size_t i=0;i<sizeof(blob);++i) EEPROM.write(EEPROM_BASE + i, p[i]);
  EEPROM.commit();
}

static bool pair_load_from_eeprom(){
  PairPersist blob{};
  uint8_t* p = reinterpret_cast<uint8_t*>(&blob);
  for (size_t i=0;i<sizeof(blob);++i) p[i] = EEPROM.read(EEPROM_BASE + i);

  if (blob.magic != PP_MAGIC || blob.ver != PP_VER) return false;
  const size_t crc_len = sizeof(blob) - sizeof(blob.crc);
  if (crc16_ccitt(reinterpret_cast<const uint8_t*>(&blob), crc_len) != blob.crc) return false;
  if (blob.sid_len > sizeof(blob.sid)) return false;

  // Restore into current RAM state
  g_paired_sid_len = blob.sid_len;
  if (g_paired_sid_len) memcpy(g_paired_sid, blob.sid, g_paired_sid_len);
  g_paired = (g_paired_sid_len > 0);

  memcpy(g_bridge_mac, blob.bridge_mac, 6);
  g_wifi_channel = blob.wifi_ch;

  return g_paired;
}

static void pair_clear_in_eeprom(){
  for (int i=0;i<4;i++) EEPROM.write(EEPROM_BASE + i, 0); // clear magic
  EEPROM.commit();
}

/* ============ Forward declarations (audio + ESPNOW RX) ==================== */
static void audio_out_begin(uint32_t sr_hz);
static void audio_out_end();
static void espnow_rx_cb(const uint8_t* mac, const uint8_t* data, int len);

/* =========================== Pairing reset ================================ */
static void robot_forget_pairing_state(){
  g_paired=false;
  g_paired_sid_len=0;
  memset(g_paired_sid,0,sizeof(g_paired_sid));

  // stop audio on unpair
  audio_out_end();

  if(g_espnow_inited){ esp_now_deinit(); g_espnow_inited=false; }
  g_bridge_peer_set=false;
  memset(g_bridge_mac,0,sizeof(g_bridge_mac));

  g_wifi_channel=0;
  esp_wifi_set_promiscuous(false);
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);

  g_resp_pending=false; g_resp_due_ms=0; g_last_resp_ms=0;
  s_link_up = false; // explicitly drop link state

  pair_clear_in_eeprom();
}

/* ====================== Wi-Fi RSSI sampling (promiscuous) ================= */
static volatile int    s_wifi_rssi_dbm = -128;   // last bridge RSSI (instant)
static volatile bool   s_wifi_has_rssi = false;
static float           s_wifi_rssi_ewma = -128.0f;
static uint32_t        s_wifi_last_ms   = 0;

static float ewma(float cur, float sample, float alpha){ return cur*(1.0f-alpha) + sample*alpha; }
static uint8_t pct_from_dbm(float dbm, float min_dbm, float max_dbm){
  if (dbm <= min_dbm) return 0; if (dbm >= max_dbm) return 100;
  float pct = (dbm - min_dbm) * 100.0f / (max_dbm - min_dbm);
  if (pct < 0) pct = 0; if (pct > 100) pct = 100;
  return (uint8_t)lroundf(pct);
}

// 802.11 MAC header (24 bytes)
typedef struct { uint16_t frame_ctrl; uint16_t duration_id; uint8_t addr1[6]; uint8_t addr2[6]; uint8_t addr3[6]; uint16_t seq_ctrl; } wifi_ieee80211_mac_hdr_t;
typedef struct { wifi_ieee80211_mac_hdr_t hdr; uint8_t payload[0]; } wifi_ieee80211_packet_t;

// Promiscuous callback — only record RSSI from *paired* bridge MAC
static void IRAM_ATTR promisc_cb(void* buf, wifi_promiscuous_pkt_type_t type){
  if (!g_bridge_peer_set || !buf) return;
  if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t* ppkt = (const wifi_promiscuous_pkt_t*)buf;
  const wifi_ieee80211_packet_t* ipkt = (const wifi_ieee80211_packet_t*)ppkt->payload;
  const uint8_t* sa = ipkt->hdr.addr2; // transmitter
  if (memcmp(sa, g_bridge_mac, 6) != 0) return;
  s_wifi_rssi_dbm = (int)ppkt->rx_ctrl.rssi;  // signed dBm
  s_wifi_has_rssi = true;
  s_wifi_last_ms  = (uint32_t)millis();
}

// Bring up STA on a specific channel; enable promiscuous sniff after ESPNOW
static void wifi_boot_sta(uint8_t ch) {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.disconnect(false, true);
  esp_wifi_set_promiscuous(false);               // reset
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  g_wifi_channel = ch;
}
static void start_wifi_sniffer_if_needed(){
  wifi_promiscuous_filter_t f{}; f.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(&promisc_cb);
  esp_wifi_set_promiscuous(true);
}

/* =========================== LoRa TX helpers ============================== */
static void lora_tx_frame(uint8_t type, const uint8_t* pay, uint16_t len){
  uint8_t frame[256]; uint8_t* p=frame;
  *p++=SOF0; *p++=SOF1; *p++=type; wr16(p,len); p+=2;
  if(len&&pay){ memcpy(p,pay,len); p+=len; }
  uint16_t crc=crc16_ccitt(frame+2,(size_t)(1+2+len)); wr16(p,crc); p+=2;
  LoRa.beginPacket(); LoRa.write(frame,(size_t)(p-frame)); LoRa.endPacket(); LoRa.receive();
}

// PAIR_OK / PAIR_FAIL payload helper
static void send_pair_result(uint8_t reply_type){
  uint8_t payload[2+sizeof(g_name16)];
  wr16(payload,g_name16_len);
  if(g_name16_len) memcpy(payload+2,g_name16,g_name16_len);
  lora_tx_frame(reply_type,payload,(uint16_t)(2+g_name16_len));
}

// FOUND_RESP with jitter (to de-collide many robots responding)
static void send_found_resp(){
  if(!g_resp_pending) return;
  uint32_t now=millis(); if((int32_t)(now-g_resp_due_ms)<0) return;
  uint8_t payload[2+sizeof(g_name16)];
  wr16(payload,g_name16_len);
  if(g_name16_len) memcpy(payload+2,g_name16,g_name16_len);
  lora_tx_frame(FOUND_RESP,payload,(uint16_t)(2+g_name16_len));
  g_last_resp_ms=now; g_resp_pending=false;
}

/* ==================== Command ACK (with tiny guard) ======================= */
static uint32_t g_last_cmd_ack_ms = 0;
static constexpr uint32_t ACK_GUARD_MS = 40;  // protects ACK from being trampled by telemetry

static void send_cmd_ack(){
  uint8_t pay[2 + sizeof(g_name16)];
  wr16(pay, g_name16_len);
  if (g_name16_len) memcpy(pay+2, g_name16, g_name16_len);
  lora_tx_frame(CMD_ACK, pay, (uint16_t)(2 + g_name16_len));
  g_last_cmd_ack_ms = millis();
#if BZ_EN_CMD_ACK
  buzz_enqueue(BZ_ACK_OK, BZLEN(BZ_ACK_OK));
#endif
}

/* ================== Duplicate command suppression ========================= */
static uint8_t  g_last_cmd_type = 0xFF;
static uint16_t g_last_cmd_hpm  = 0xFFFF;
static uint32_t g_last_cmd_ms   = 0;
static constexpr uint32_t DUPLICATE_CMD_WINDOW_MS = 1500;

static inline bool is_duplicate_cmd(uint8_t type, uint16_t hpm){
  uint32_t now = millis();
  if (g_last_cmd_type == type && g_last_cmd_hpm == hpm && (uint32_t)(now - g_last_cmd_ms) <= DUPLICATE_CMD_WINDOW_MS) return true;
  g_last_cmd_type = type; g_last_cmd_hpm  = hpm; g_last_cmd_ms   = now; return false;
}

/* =========================== Battery / RSSI =============================== */
static int read_battery_percent(){
  int16_t raw=ads.readADC_SingleEnded(0);
  float v_in=raw*0.1875f/1000.0f;     // ADS1115 LSB in V
  float battV=v_in*10.895f;           // divider
  int pct=map((int)(battV*1000),18000,25200,0,100);
  return constrain(pct,0,100);
}

// LoRa RSSI EWMA for RLORA
static float    s_lora_rssi_ewma = -128.0f;
static uint32_t s_lora_last_ms   = 0;

/* ============================== OLED helpers ============================== */
static void oled_draw_logo(){
  if (!g_oled_ok) return;
  g_oled.clearDisplay();
  g_oled.drawBitmap(0, 0, BH_LOGO, BH_LOGO_W, BH_LOGO_H, SSD1306_WHITE);
  g_oled.display();
}
static void oled_draw_battery(){
  if (!g_oled_ok) return;
  int pct = read_battery_percent();
  g_oled.clearDisplay();
  int x=6, y=20, w=100, h=40;
  g_oled.drawRect(x, y, w, h, SSD1306_WHITE);
  g_oled.fillRect(x+w, y+6, 6, h-12, SSD1306_WHITE); // nub
  int fillw = map(pct, 0, 100, 0, w-4);
  g_oled.fillRect(x+2, y+2, fillw, h-4, SSD1306_WHITE);
  g_oled.setTextColor(SSD1306_WHITE);
  g_oled.setTextSize(2);
  g_oled.setCursor(10, 0);
  g_oled.print("BAT "); g_oled.print(pct); g_oled.print('%');
  g_oled.display();
}

/* =================== Telemetry builder (RDATA_RES) ======================== */
static void gps_feed(){ while (Serial2.available()) gps.encode((uint8_t)Serial2.read()); }

static void send_robot_data_full(){
  // Payload: [u16 name][name16][25 bytes]
  uint8_t payload[2 + sizeof(g_name16) + 25];
  uint16_t o=0;

  // Name
  wr16(payload+o, g_name16_len); o+=2;
  if(g_name16_len){ memcpy(payload+o, g_name16, g_name16_len); o+=g_name16_len; }

  // Compute RWIFI from EWMA (timeout → 0)
  uint32_t now = millis();
  bool wifi_fresh = (s_wifi_last_ms != 0) && ((uint32_t)(now - s_wifi_last_ms) <= 3000);
  float wifi_dbm = wifi_fresh ? s_wifi_rssi_ewma : -128.0f;
  uint8_t rwifi = wifi_fresh ? pct_from_dbm(wifi_dbm, -90.0f, -50.0f) : 0;

  // Compute RLORA from EWMA of LoRa.packetRssi() (timeout → 0)
  bool lora_fresh = (s_lora_last_ms != 0) && ((uint32_t)(now - s_lora_last_ms) <= 2000);
  float lora_dbm = lora_fresh ? s_lora_rssi_ewma : -128.0f;
  uint8_t rlora = lora_fresh ? pct_from_dbm(lora_dbm, -120.0f, -40.0f) : 0;

  // GPS fields
  gps_feed();
  uint8_t sat = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;
  uint8_t fix = (gps.location.isValid() ? 1 : 0);
  float spd  = gps.speed.isValid()     ? (float)gps.speed.kmph()     : 0.0f;
  float lat  = gps.location.isValid()  ? (float)gps.location.lat()  : 0.0f;
  float lon  = gps.location.isValid()  ? (float)gps.location.lng()  : 0.0f;
  float alt  = gps.altitude.isValid()  ? (float)gps.altitude.meters(): 0.0f;
  float hdop = gps.hdop.isValid()      ? (float)gps.hdop.hdop()     : 0.0f;

  // 25B data block: RBAT, RWIFI, RLORA, SAT, FIX, then 5 floats
  uint8_t *d = payload + o;
  g_rbat_last = (uint8_t)read_battery_percent(); // RBAT (also feeds low-batt)
  d[0] = g_rbat_last;
  d[1] = rwifi;                           // RWIFI
  d[2] = rlora;                           // RLORA
  d[3] = sat;                             // SAT
  d[4] = fix;                             // FIX
  memcpy(d+5 , &spd, 4);
  memcpy(d+9 , &lat, 4);
  memcpy(d+13, &lon, 4);
  memcpy(d+17, &alt, 4);
  memcpy(d+21, &hdop,4);
  o += 25;

  lora_tx_frame(RDATA_RES, payload, o);
}

/* ============================== Motor control ============================= */
static constexpr uint16_t HPM_MIN_INPUT = 0;
static constexpr uint16_t HPM_MAX_INPUT = 450;
static inline uint32_t map_hpm_to_duty(uint16_t hpm){
   if (hpm > HPM_MAX_INPUT) hpm = HPM_MAX_INPUT;
    return ((uint32_t)hpm * PWM_MAX + (HPM_MAX_INPUT/2)) / HPM_MAX_INPUT;
   }

static void motor_hw_init(){
  pinMode(R_EN_PIN, OUTPUT); pinMode(L_EN_PIN, OUTPUT);
  digitalWrite(R_EN_PIN, LOW); digitalWrite(L_EN_PIN, LOW);
  ledcSetup(CH_RPWM, PWM_FREQ_HZ, PWM_RES_BITS); ledcSetup(CH_LPWM, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(RPWM_PIN, CH_RPWM); ledcAttachPin(LPWM_PIN, CH_LPWM);
  ledcWrite(CH_RPWM, 0); ledcWrite(CH_LPWM, 0);
}
static void motor_start(uint16_t hpm){
  uint32_t duty = map_hpm_to_duty(hpm);
  digitalWrite(R_EN_PIN, HIGH); digitalWrite(L_EN_PIN, HIGH);
  ledcWrite(CH_LPWM, duty); ledcWrite(CH_RPWM, 0);
}
static void motor_stop(){
  ledcWrite(CH_RPWM, 0); ledcWrite(CH_LPWM, 0);
  digitalWrite(R_EN_PIN, LOW); digitalWrite(L_EN_PIN, LOW);
}

/* ================= Frame parser (LoRa & ESP-NOW payloads) ================= */
static bool parse_frame(const uint8_t* buf, size_t n, uint8_t* o_type, const uint8_t** o_pay, uint16_t* o_len){
  if(n<7) return false; if(buf[0]!=SOF0||buf[1]!=SOF1) return false;
  uint8_t  type=buf[2]; uint16_t len=rd16(&buf[3]); size_t need=(size_t)(2+1+2+len+2);
  if(n!=need) return false;
  uint16_t rxcrc=rd16(&buf[5+len]); uint16_t calcc=crc16_ccitt(buf+2,(size_t)(1+2+len));
  if(rxcrc!=calcc) return false;
  *o_type=type; *o_len=len; *o_pay=(len?(buf+5):nullptr); return true;
}

/* =========================== LoRa RX state machine ======================== */
static void lora_rx(){
  int psize = LoRa.parsePacket();
  if (psize <= 0) return;

  // Update LoRa RSSI EWMA for RLORA
  int pktRssi = LoRa.packetRssi();
  if (pktRssi < 0) {
    if (s_lora_last_ms == 0) s_lora_rssi_ewma = (float)pktRssi;
    else                     s_lora_rssi_ewma = ewma(s_lora_rssi_ewma, (float)pktRssi, 0.2f);
    s_lora_last_ms = millis();
  }

  // Read full packet
  uint8_t buf[255]; int n = 0;
  while (LoRa.available() && n < (int)sizeof(buf)) buf[n++] = (uint8_t)LoRa.read();

  // Parse framed payload
  uint8_t type; const uint8_t* pay; uint16_t len;
  if (!parse_frame(buf, (size_t)n, &type, &pay, &len)) return;

  /* ---- DISCOVER_REQ: respond with FOUND_RESP (jittered, single) ---- */
  if (type == DISCOVER_REQ && len == 0) {
    bool allow_resp = !g_paired || paired_but_lonely();
    if (!allow_resp) return;
  #if BZ_EN_DISCOVER
    buzz_enqueue(BZ_DISCOVER, BZLEN(BZ_DISCOVER));
  #endif
    uint32_t now = millis();
    if ((uint32_t)(now - g_last_resp_ms) < RESP_COOLDOWN_MS) return;
    if (!g_resp_pending) {
      uint32_t span   = (JITTER_MAX_MS - JITTER_MIN_MS + 1);
      uint32_t jitter = JITTER_MIN_MS + (span ? (uint32_t)random(span) : 0);
      g_resp_due_ms   = now + jitter;
      g_resp_pending  = true;
    }
    return;
  }

  /* ----------------------------- PAIR_REQ -------------------------------- */
  if (type == PAIR_REQ) {
    // PAIR_REQ: [u16 sidB][sid16][u16 nameB][name16][u8=32][32B hash]
    const uint8_t* p = pay; uint16_t r = len;

    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p; p += sidB; r -= sidB;

    if (r < 2) return;
    uint16_t nameB = rd16(p); p += 2; r -= 2;
    if (nameB > r) return;
    const uint8_t* n16 = p; p += nameB; r -= nameB;

    if (!utf16_equals_robot_name(n16, nameB)) return;

    // Early failure: missing hash length
    if (r < 1) {
      send_pair_result(PAIR_FAIL);
    #if BZ_EN_PAIR_FAIL
      buzz_enqueue(BZ_PAIR_FAIL, BZLEN(BZ_PAIR_FAIL));
    #endif
      return;
    }

    // Hash length must be 32 and there must be 32 bytes available
    uint8_t hlen = *p++; r -= 1;
    if (hlen != 32 || r < 32) {
      send_pair_result(PAIR_FAIL);
    #if BZ_EN_PAIR_FAIL
      buzz_enqueue(BZ_PAIR_FAIL, BZLEN(BZ_PAIR_FAIL));
    #endif
      return;
    }

    // Compare 32B SHA-256 hash against our precomputed g_pwd_hash
    bool ok = (memcmp(p, g_pwd_hash, 32) == 0);

    if (ok) {
      // Accept/refresh SID if never paired OR paired-but-lonely
      if (!g_paired || paired_but_lonely()) {
        g_paired_sid_len = (sidB > sizeof(g_paired_sid)) ? (uint16_t)sizeof(g_paired_sid) : sidB;
        if (g_paired_sid_len) memcpy(g_paired_sid, sid, g_paired_sid_len);
        g_paired = true;
        g_resp_pending = false;
        bridge_seen();                 // sets link-up & LINK_UP tone elsewhere
        pair_save_to_eeprom();
      #if BZ_EN_ACTIVE_ROBOT
        buzz_enqueue(BZ_ACTIVE_SWITCH, BZLEN(BZ_ACTIVE_SWITCH));
      #endif
      }

      send_pair_result(PAIR_OK);
    #if BZ_EN_PAIR_OK
      buzz_enqueue(BZ_PAIR_OK, BZLEN(BZ_PAIR_OK));
    #endif
    } else {
      send_pair_result(PAIR_FAIL);
    #if BZ_EN_PAIR_FAIL
      buzz_enqueue(BZ_PAIR_FAIL, BZLEN(BZ_PAIR_FAIL));
    #endif
    }
    return;
  }

  /* ------------------------------ MAC_REQ -------------------------------- */
  if (type == MAC_REQ) {
    if (!g_paired) return;

    const uint8_t* p = pay; uint16_t r = len;

    // (1) Verify SID
    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p; p += sidB; r -= sidB;
    if (sidB != g_paired_sid_len || memcmp(sid, g_paired_sid, sidB) != 0) return;
    bridge_seen();  // mark bridge alive on valid SID packet

    // (2) Read CH + Bridge MAC
    if (r < 1 + 6) return;
    uint8_t ch = *p++; r -= 1;
    memcpy(g_bridge_mac, p, 6); p += 6; r -= 6;

    // (3) Bring up ESPNOW + whitelist + RX cb
    g_wifi_channel = ch ? ch : DEFAULT_ROBOT_ESPNOW_CH;
    wifi_boot_sta(g_wifi_channel);

    if (!g_espnow_inited) {
      if (esp_now_init() == ESP_OK) {
        g_espnow_inited = true;
        esp_now_register_recv_cb(espnow_rx_cb);
        esp_now_register_send_cb([](const uint8_t*, esp_now_send_status_t){});
      }
    } else {
      esp_now_register_recv_cb(espnow_rx_cb);
    }

    if (g_espnow_inited) {
      esp_now_peer_info_t peer{}; memset(&peer, 0, sizeof(peer));
      memcpy(peer.peer_addr, g_bridge_mac, 6);
      peer.channel = g_wifi_channel;
      peer.encrypt = false;
      esp_now_del_peer(peer.peer_addr);
      if (esp_now_add_peer(&peer) == ESP_OK) g_bridge_peer_set = true;
    }

    start_wifi_sniffer_if_needed();

    // (4) Persist MAC/CH only if changed
    PairPersist cur{};
    uint8_t* pp = reinterpret_cast<uint8_t*>(&cur);
    for (size_t i = 0; i < sizeof(cur); ++i) pp[i] = EEPROM.read(EEPROM_BASE + i);
    bool mac_diff = memcmp(cur.bridge_mac, g_bridge_mac, 6) != 0;
    bool ch_diff  = (cur.wifi_ch != g_wifi_channel);
    if (mac_diff || ch_diff) pair_save_to_eeprom();

    // (5) Reply: [u16 name][name16][u8 robot_ch][6B robot_mac]
    uint8_t robot_mac[6] = {0};
    if (esp_read_mac(robot_mac, ESP_MAC_WIFI_STA) != ESP_OK) { esp_wifi_get_mac(WIFI_IF_STA, robot_mac); }

    uint8_t outp[2 + sizeof(g_name16) + 1 + 6]; uint16_t out = 0;
    wr16(outp + out, g_name16_len); out += 2;
    if (g_name16_len) { memcpy(outp + out, g_name16, g_name16_len); out += g_name16_len; }
    outp[out++] = g_wifi_channel;
    memcpy(outp + out, robot_mac, 6); out += 6;

    lora_tx_frame(MAC_RES, outp, out);
    return;
  }

  /* ------------------------------ RDATA_REQ ------------------------------- */
  if (type == RDATA_REQ) {
    if (!g_paired) return;
    const uint8_t* p = pay; uint16_t r = len;
    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p;
    if (sidB != g_paired_sid_len || memcmp(sid, g_paired_sid, sidB) != 0) return;
    bridge_seen();  // valid telemetry poll from bridge
    if (g_last_cmd_ack_ms != 0 && (uint32_t)(millis() - g_last_cmd_ack_ms) < ACK_GUARD_MS) { delay(ACK_GUARD_MS); }
    send_robot_data_full();
    return;
  }

  /* ------------------------------ UNPAIR_REQ ------------------------------ */
  if (type == UNPAIR_REQ) {
    const uint8_t* p = pay; uint16_t r = len;
    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p; p += sidB; r -= sidB;
    if (g_paired) { if (sidB != g_paired_sid_len || memcmp(sid, g_paired_sid, sidB) != 0) return; }
    if (r < 2) return;
    uint16_t nameB = rd16(p); p += 2; r -= 2;
    if (nameB > r) return;
    const uint8_t* n16 = p;
    if (!utf16_equals_robot_name(n16, nameB)) return;
    bridge_seen();               // counts as valid command from bridge
    robot_forget_pairing_state();
    return;
  }

  /* ============================ MOTOR COMMANDS ============================ */
  if (type == MOTOR_START_CMD) {
    if (!g_paired) return;
    const uint8_t* p = pay; uint16_t r = len;
    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p; p += sidB; r -= sidB;
    if (sidB != g_paired_sid_len || memcmp(sid, g_paired_sid, sidB) != 0) return;
    bridge_seen();               // valid command observed
    if (r < 2) return;
    uint16_t hpm = rd16(p);
    if (!is_duplicate_cmd(MOTOR_START_CMD, hpm)) { motor_start(hpm); }
    send_cmd_ack();              // gated beep happens in send_cmd_ack() via BZ_EN_CMD_ACK
    return;
  }

  if (type == MOTOR_STOP_CMD) {
    if (!g_paired) return;
    const uint8_t* p = pay; uint16_t r = len;
    if (r < 2) return;
    uint16_t sidB = rd16(p); p += 2; r -= 2;
    if (sidB > r) return;
    const uint8_t* sid = p;
    if (sidB != g_paired_sid_len || memcmp(sid, g_paired_sid, sidB) != 0) return;
    bridge_seen();               // valid command observed
    if (!is_duplicate_cmd(MOTOR_STOP_CMD, 0)) { motor_stop(); }
    send_cmd_ack();              // gated beep happens in send_cmd_ack() via BZ_EN_CMD_ACK
    return;
  }
}

/* ======================= AUDIO OUTPUT (PCM5102 via I2S) ================== */
// Pins
static constexpr int DAC_BCK_PIN = 26;   // BCK
static constexpr int DAC_WS_PIN  = 33;   // L/R clock (word select)
static constexpr int DAC_DOUT_PIN= 27;   // DIN

// Loudness control (0 = loudest; higher = quieter).
static volatile uint8_t g_audio_atten_bits = 2;

// Defer I2S start out of ESP-NOW callback
static volatile bool     s_audio_start_pending = false;
static volatile uint32_t s_audio_start_sr_hz  = 24000;

// Max samples per 10 ms packet (24 kHz → 240)
static constexpr int AUDIO_MAX_SAMPLES = 240;

struct AudioPkt { uint16_t seq; uint16_t ns; uint32_t sr_hz; uint8_t ch; uint8_t ulaw[AUDIO_MAX_SAMPLES]; };

static QueueHandle_t s_audioQ = nullptr;
static TaskHandle_t  s_audioTask = nullptr;
static volatile bool s_audioStarted = false;
static volatile uint32_t s_audio_sr = 16000;

/* μ-law → linear16 */
static inline int16_t ulaw2linear(uint8_t u){ u = ~u; int sign = (u & 0x80); int exp  = (u >> 4) & 0x07; int man  = (u & 0x0F); int v = ((man << 3) + 0x84) << exp; v -= 0x84; int16_t s = (int16_t)(v > 32635 ? 32635 : v); return sign ? -s : s; }

/* ===== Anti-howl + tone shaping ===== */
static const bool  kDEHOWL_ENABLE = true;
static float       kHPF_HZ   = 160.0f;   // raise to kill low boom
static float       kLPF_HZ   = 3400.0f;  // tighten top end
static float       kNOTCH_Q  = 14.0f;    // 12–18 good; higher = narrower

// De-emphasis to match bridge pre-emphasis (bridge uses 0.75)
static constexpr float DE_EMPH_A = 0.75f;
static float s_de_y_prev = 0.0f;         // state: x̂[n-1]

// Adaptive notch targets (auto-updated each packet)
static float g_notch1_fc = 900.0f;
static float g_notch2_fc = 1600.0f;

struct Biquad { float b0,b1,b2,a1,a2; float z1,z2; };
static Biquad g_hpf, g_n1, g_n2, g_lpf;

static void biquad_set(Biquad& q, float b0,float b1,float b2,float a1,float a2){ q.b0=b0; q.b1=b1; q.b2=b2; q.a1=a1; q.a2=a2; q.z1=0; q.z2=0; }
static void biquad_make_lowpass(Biquad& q, float sr, float fc, float Q=0.7071f){ float w = 2.0f*PI*fc/sr, c = cosf(w), s = sinf(w); float alpha = s/(2.0f*Q); float b0=(1.0f-c)*0.5f, b1=1.0f-c, b2=(1.0f-c)*0.5f; float a0=1.0f+alpha, a1=-2.0f*c, a2=1.0f-alpha; biquad_set(q, b0/a0, b1/a0, b2/a0, a1/a0, a2/a0); }
static void biquad_make_highpass(Biquad& q, float sr, float fc, float Q=0.7071f){ float w = 2.0f*PI*fc/sr, c = cosf(w), s = sinf(w); float alpha = s/(2.0f*Q); float b0=(1.0f+c)*0.5f, b1=-(1.0f+c), b2=(1.0f+c)*0.5f; float a0=1.0f+alpha, a1=-2.0f*c, a2=1.0f-alpha; biquad_set(q, b0/a0, b1/a0, b2/a0, a1/a0, a2/a0); }
static void biquad_make_notch(Biquad& q, float sr, float fc, float Q){ float w = 2.0f*PI*fc/sr, c = cosf(w), s = sinf(w); float alpha = s/(2.0f*Q); float b0=1.0f, b1=-2.0f*c, b2=1.0f; float a0=1.0f+alpha, a1=-2.0f*c, a2=1.0f-alpha; biquad_set(q, b0/a0, b1/a0, b2/a0, a1/a0, a2/a0); }
static inline float biquad_process(Biquad& q, float x){ float y = q.b0*x + q.z1; q.z1 = q.b1*x + q.z2 - q.a1*y; q.z2 = q.b2*x - q.a2*y; return y; }
static void audio_filters_init(uint32_t sr){ if (!kDEHOWL_ENABLE) return; biquad_make_highpass(g_hpf, sr, kHPF_HZ); biquad_make_notch  (g_n1 , sr, g_notch1_fc, kNOTCH_Q); biquad_make_notch  (g_n2 , sr, g_notch2_fc, kNOTCH_Q); biquad_make_lowpass(g_lpf, sr, kLPF_HZ); }
static inline float de_emphasis(float x){ float y = x + DE_EMPH_A * s_de_y_prev; s_de_y_prev = y; return y; }
static inline float audio_filter_sample(float x){ x = de_emphasis(x); if (!kDEHOWL_ENABLE) return x; x = biquad_process(g_hpf, x); x = biquad_process(g_n1 , x); x = biquad_process(g_n2 , x); x = biquad_process(g_lpf, x); return x; }

// ---- Adaptive notch selection via Goertzel ----
static const int   FB_NUM = 10; static float s_fb_freqs[FB_NUM]; static float s_fb_energy[FB_NUM]; static uint32_t s_fb_last_upd_ms = 0;
static inline float goertzel_energy(const int16_t* x, uint16_t n, float sr, float f){ float w = 2.0f*PI*f/sr; float cw = cosf(w); float coeff = 2.0f*cw; float s0=0, s1=0, s2=0; for (uint16_t i=0;i<n;i++){ s0 = (float)x[i] + coeff*s1 - s2; s2 = s1; s1 = s0; } float power = s1*s1 + s2*s2 - coeff*s1*s2; return power / (float)n; }
static void fb_bins_init(uint32_t sr){ float freqs[FB_NUM] = {700, 850, 1000, 1200, 1400, 1600, 1850, 2100, 2400, 2800}; for (int i=0;i<FB_NUM;i++){ s_fb_freqs[i]=freqs[i]; s_fb_energy[i]=0.0f; } s_fb_last_upd_ms = 0; }
static void adaptive_notch_update(const int16_t* mono, uint16_t n, uint32_t sr){ if (!kDEHOWL_ENABLE) return; uint32_t now = millis(); if (now - s_fb_last_upd_ms < 120) return; s_fb_last_upd_ms = now; for (int i=0;i<FB_NUM;i++){ float e = goertzel_energy(mono, n, (float)sr, s_fb_freqs[i]); s_fb_energy[i] = 0.7f*s_fb_energy[i] + 0.3f*e; } int best1=-1, best2=-1; for (int i=0;i<FB_NUM;i++){ if (best1<0 || s_fb_energy[i] > s_fb_energy[best1]) best1 = i; } for (int i=0;i<FB_NUM;i++){ if (i==best1) continue; if (fabsf(s_fb_freqs[i]-s_fb_freqs[best1]) < 200.0f) continue; if (best2<0 || s_fb_energy[i] > s_fb_energy[best2]) best2 = i; } if (best1>=0){ float f1 = s_fb_freqs[best1]; if (fabsf(f1 - g_notch1_fc) > 60.0f){ g_notch1_fc = f1; biquad_make_notch(g_n1, sr, g_notch1_fc, kNOTCH_Q); } } if (best2>=0){ float f2 = s_fb_freqs[best2]; if (fabsf(f2 - g_notch2_fc) > 60.0f){ g_notch2_fc = f2; biquad_make_notch(g_n2, sr, g_notch2_fc, kNOTCH_Q); } } }

/* ---- AGC/Limiter (adds extra attenuation bits when loud/tonal) ---- */
static uint8_t s_dyn_atten_bits = 0; static uint32_t s_agc_last_rel_ms = 0; static const int kRMS_TARGET = 1400; static const int kRMS_HIGH = 1900; static const int kRMS_LOW = 1000; static const uint32_t kRELAX_MS = 500;
static inline void agc_update(int rms){ if (rms > kRMS_HIGH && s_dyn_atten_bits < 4){ s_dyn_atten_bits++; s_agc_last_rel_ms = millis(); } else if (rms < kRMS_LOW && s_dyn_atten_bits > 0){ uint32_t now = millis(); if (now - s_agc_last_rel_ms > kRELAX_MS){ s_dyn_atten_bits--; s_agc_last_rel_ms = now; } } }

/* ---- PLC / jitter helpers ---- */
static uint16_t s_seq_expected = 0; static bool s_have_seq = false; static int16_t s_last_out[AUDIO_MAX_SAMPLES]; static uint16_t s_last_n = 0; static bool s_have_last = false;

/* ---- I2S start/stop ---- */
static void audio_out_begin(uint32_t sr_hz){
  if (s_audioStarted) return; s_audio_sr = sr_hz;
  i2s_config_t cfg{}; cfg.mode=(i2s_mode_t)(I2S_MODE_MASTER|I2S_MODE_TX); cfg.sample_rate=(int)sr_hz; cfg.bits_per_sample=I2S_BITS_PER_SAMPLE_16BIT; cfg.channel_format=I2S_CHANNEL_FMT_RIGHT_LEFT;
#if defined(I2S_COMM_FORMAT_STAND_I2S)
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
#else
  cfg.communication_format = (i2s_comm_format_t)0x01;
#endif
  cfg.intr_alloc_flags=0; cfg.dma_buf_count=8; cfg.dma_buf_len=256; cfg.use_apll=true; cfg.tx_desc_auto_clear=true; cfg.fixed_mclk=0;
  i2s_pin_config_t pins{};
#ifdef I2S_PIN_NO_CHANGE
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
#endif
  pins.bck_io_num=DAC_BCK_PIN; pins.ws_io_num=DAC_WS_PIN; pins.data_out_num=DAC_DOUT_PIN; pins.data_in_num=-1;
  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) return;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) { i2s_driver_uninstall(I2S_NUM_0); return; }
  i2s_set_clk(I2S_NUM_0, sr_hz, I2S_BITS_PER_SAMPLE_16BIT, I2S_CHANNEL_STEREO);
  i2s_zero_dma_buffer(I2S_NUM_0);
  audio_filters_init(sr_hz); fb_bins_init(sr_hz);
  s_dyn_atten_bits = 0; s_de_y_prev = 0.0f; s_have_seq=false; s_have_last=false;
  if (!s_audioQ)    s_audioQ = xQueueCreate(12, sizeof(AudioPkt));
  if (!s_audioTask) {
    xTaskCreatePinnedToCore(
      [](void*){
        int16_t stereo[2 * AUDIO_MAX_SAMPLES]; int16_t mono_buf[AUDIO_MAX_SAMPLES]; uint32_t last_ms = 0;
        for(;;){
          AudioPkt pkt; if (xQueueReceive(s_audioQ, &pkt, portMAX_DELAY) != pdTRUE) continue;
          if (!s_have_seq) { s_seq_expected = pkt.seq; s_have_seq = true; } else { uint16_t diff = (uint16_t)(pkt.seq - s_seq_expected); if (diff != 0){ if (diff < 8 && s_have_last) { float plc_gain = 0.92f; for(uint16_t m=0; m<diff; ++m){ uint16_t nplc = s_last_n; for(uint16_t i=0;i<nplc;i++){ float y = (float)s_last_out[i] * plc_gain; if (y > 32767.0f) y = 32767.0f; if (y < -32768.0f) y = -32768.0f; int16_t ys = (int16_t)y; stereo[2*i]=ys; stereo[2*i+1]=ys; } size_t to_write = (size_t)nplc * 2 * sizeof(int16_t); size_t wrote=0; i2s_write(I2S_NUM_0, (const void*)stereo, to_write, &wrote, portMAX_DELAY); s_seq_expected++; plc_gain *= 0.92f; } } else { s_seq_expected = pkt.seq; } } }
          bool do_ramp = false; uint32_t now = millis(); if (now - last_ms > 120) do_ramp = true; last_ms = now;
          uint16_t n = pkt.ns; if (n > AUDIO_MAX_SAMPLES) n = AUDIO_MAX_SAMPLES;
          for (uint16_t i=0;i<n;i++){ int16_t s = ulaw2linear(pkt.ulaw[i]); uint8_t att = g_audio_atten_bits + s_dyn_atten_bits; if (att) s = (int16_t)(s >> att); if (do_ramp){ const int rampN = 80; int k = (i < rampN) ? i : rampN; s = (int16_t)((int32_t)s * k / rampN); if (i == rampN-1) do_ramp = false; } mono_buf[i] = s; }
          adaptive_notch_update(mono_buf, n, s_audio_sr);
          long sumsq = 0; for (uint16_t i=0;i<n;i++){ float xf = (float)mono_buf[i]; xf = audio_filter_sample(xf); if (xf > 32767.0f) xf = 32767.0f; if (xf < -32768.0f) xf = -32768.0f; int16_t y = (int16_t)xf; sumsq += (long)y * (long)y; stereo[2*i]=y; stereo[2*i+1]=y; s_last_out[i] = y; }
          s_last_n = n; s_have_last = true; int rms = (int)sqrtf((float)sumsq / (float)n); agc_update(rms);
          size_t to_write = (size_t)n * 2 * sizeof(int16_t); size_t wrote=0; i2s_write(I2S_NUM_0, (const void*)stereo, to_write, &wrote, portMAX_DELAY);
          s_seq_expected++; // consumed this packet
        }
      },
      "audio_tx", 4096, nullptr, 2, &s_audioTask, 1
    );
  }
  s_audioStarted = true;
#if BZ_EN_MIC_ON
  buzz_enqueue(BZ_MIC_ON, BZLEN(BZ_MIC_ON));
#endif
}

static void audio_out_end(){
  if (!s_audioStarted) return;
  if (s_audioTask) { vTaskDelete(s_audioTask); s_audioTask = nullptr; }
  if (s_audioQ)     { vQueueDelete(s_audioQ);  s_audioQ = nullptr;    }
  i2s_driver_uninstall(I2S_NUM_0);
  s_audioStarted = false;
}

/* ============ ESP-NOW RX callback: AUDIO_FRAME/KEEP_ALIVE ================= */
static void espnow_rx_cb(const uint8_t* mac, const uint8_t* data, int len){
  if (!mac || !data || len <= 0) return; if (!g_bridge_peer_set || memcmp(mac, g_bridge_mac, 6)!=0) return; // only paired bridge
  bridge_seen();
  uint8_t type; const uint8_t* pay; uint16_t plen; if (!parse_frame(data, (size_t)len, &type, &pay, &plen)) return;
  if (type == KEEP_ALIVE) { return; } // RSSI via promiscuous
  if (type == AUDIO_FRAME && plen >= 4) {
    uint16_t seq = (uint16_t)pay[0] | ((uint16_t)pay[1] << 8); uint8_t  srk = pay[2]; uint8_t  ch  = pay[3]; uint16_t ns  = (uint16_t)(plen - 4); if (ns > AUDIO_MAX_SAMPLES) ns = AUDIO_MAX_SAMPLES; uint32_t sr_hz = (uint32_t)srk * 1000u;
    if (!s_audioStarted) { s_audio_start_sr_hz  = sr_hz; s_audio_start_pending = true; }
    if (s_audioQ) { AudioPkt pkt{}; pkt.seq=seq; pkt.ns=ns; pkt.sr_hz=sr_hz; pkt.ch=ch; if (ns) memcpy(pkt.ulaw, pay + 4, ns); (void)xQueueSend(s_audioQ, &pkt, 0); }
  }
}

/* ============================ Arduino lifecycle =========================== */
void setup(){
  // Jitter seed (discover backoff)
  uint32_t seed = (uint32_t)(esp_timer_get_time() ^ (uint32_t)ESP.getEfuseMac()); randomSeed(seed);

  // Password hash + name UTF-16LE
  sha256_bytes((const uint8_t*)ROBOT_PASSWORD, strlen(ROBOT_PASSWORD), g_pwd_hash);
  g_name16_len = ascii_to_utf16le(ROBOT_NAME, g_name16, sizeof(g_name16));

  // I2C + ADS1115
  Wire.begin(I2C_SDA, I2C_SCL);
  ads.begin(ADS_ADDR); ads.setGain(GAIN_TWOTHIRDS); ads.setDataRate(RATE_ADS1115_128SPS);

  // OLED init (non-blocking boot screens)
  g_oled_ok = g_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (g_oled_ok){ g_oled.clearDisplay(); oled_draw_logo(); g_oled_screen = OledScreen::Logo; g_oled_since_ms = millis(); }

  // Buzzer init (+startup chirp)
  buzz_init();
#if BZ_EN_STARTUP
  buzz_enqueue(BZ_STARTUP, BZLEN(BZ_STARTUP));
#endif

  // Persisted pairing load
  pair_eeprom_begin(); bool restored = pair_load_from_eeprom(); s_last_bridge_seen_ms = millis(); s_link_up = false;

  // Restore ESP-NOW on boot if we have prior pairing + bridge MAC
  if (restored && kRestoreEspNowOnBoot) {
    const uint8_t zero6[6]={0}; if (memcmp(g_bridge_mac, zero6, 6) != 0) {
      uint8_t ch = g_wifi_channel ? g_wifi_channel : DEFAULT_ROBOT_ESPNOW_CH; wifi_boot_sta(ch);
      if (!g_espnow_inited) { if (esp_now_init()==ESP_OK) { g_espnow_inited = true; esp_now_register_recv_cb(espnow_rx_cb); esp_now_register_send_cb([](const uint8_t*, esp_now_send_status_t){}); } } else { esp_now_register_recv_cb(espnow_rx_cb); }
      if (g_espnow_inited) { esp_now_peer_info_t peer{}; memset(&peer, 0, sizeof(peer)); memcpy(peer.peer_addr, g_bridge_mac, 6); peer.channel = ch; peer.encrypt = false; esp_now_del_peer(peer.peer_addr); if (esp_now_add_peer(&peer)==ESP_OK) g_bridge_peer_set = true; }
      start_wifi_sniffer_if_needed();
    }
  }

  // GPS UART
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);

  // LoRa radio
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS); LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  LoRa.begin(LORA_FREQ_HZ); LoRa.setSignalBandwidth(LORA_BW_HZ); LoRa.setSpreadingFactor(LORA_SF); LoRa.setCodingRate4(LORA_CR);
  LoRa.setPreambleLength(LORA_PREAMBLE); LoRa.setSyncWord(LORA_SYNC); LoRa.enableCrc(); LoRa.receive();

  // Motor driver
  motor_hw_init();
}

void loop(){
  gps_feed();              // keep GPS parser fed
  lora_rx();               // protocol handler + RLORA smoothing + CMDs
  send_found_resp();       // jittered response scheduler

  // Safe place to bring up I2S (not inside Wi-Fi callback)
  if (s_audio_start_pending && !s_audioStarted) { audio_out_begin(s_audio_start_sr_hz); s_audio_start_pending = false; }

  // Update Wi-Fi RSSI EWMA (if new promisc RSSI seen)
  if (s_wifi_has_rssi) { s_wifi_has_rssi = false; if (s_wifi_last_ms==0) s_wifi_rssi_ewma = (float)s_wifi_rssi_dbm; else s_wifi_rssi_ewma = ewma(s_wifi_rssi_ewma, (float)s_wifi_rssi_dbm, 0.2f); }

  // OLED 5s toggle (Logo ↔ Battery)
  if (g_oled_ok){ uint32_t now = millis(); if ((uint32_t)(now - g_oled_since_ms) >= 5000UL){ if (g_oled_screen == OledScreen::Logo){ oled_draw_battery(); g_oled_screen = OledScreen::Batt; } else { oled_draw_logo(); g_oled_screen = OledScreen::Logo; } g_oled_since_ms = now; } }

  // Buzzer engine + periodic low-battery reminder
  uint32_t now_ms = millis(); buzz_tick(now_ms); buzz_check_low_batt(now_ms);

  // LINK_DOWN detection (paired but no bridge contact for a while)
  if (s_link_up && paired_but_lonely()) { 
  s_link_up = false;
#if BZ_EN_LINK_DOWN
  buzz_enqueue(BZ_LINK_DOWN, BZLEN(BZ_LINK_DOWN));
#endif
  }

  delay(2);
}
