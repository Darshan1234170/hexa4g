// ===========================================================================
// hexa4g_lora_gcs.ino -- HEXA4G ground-side LoRa receiver (Ra-02 / SX1278).
//
// Companion to the air-side bridge's LoRa backup tee. Receives the bundled
// MAVLink frames + ASCII beacons the aircraft transmits and presents them on
// USB serial (115200) in one of two modes:
//
//   mode log  (default)  human-readable: per-packet RSSI/SNR + decoded
//                        HEARTBEAT / position / VFR / battery / STATUSTEXT
//   mode raw             raw MAVLink bytes only, nothing else on the port --
//                        point Mission Planner at this COM port (115200) and
//                        it becomes a real read-only backup telemetry link
//
// Commands (line-based): help | status | mode log | mode raw | send <text>
// ('send' transmits a test packet the aircraft logs -- proves bidirectional
// RF without touching the flight controller).
//
// RADIO SETTINGS BELOW MUST MATCH firmware/hexa4g_bridge/config.h EXACTLY.
//
// Wiring (same pin map as the air side):
//   ESP32-S3:      SCK 13  MISO 11  MOSI 12  NSS 10  DIO0 5   RST 4
//   classic ESP32: SCK 18  MISO 19  MOSI 23  NSS 4   DIO0 32  RST 14
//
// ASCII only in this file per project rules.
// ===========================================================================

#include <string.h>
#include "lora_sx1278.h"

// ---- pin map (auto-selected like the air side) ----------------------------
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#define PIN_LORA_SCK   13
#define PIN_LORA_MISO  11
#define PIN_LORA_MOSI  12
#define PIN_LORA_NSS   10
#define PIN_LORA_DIO0   5
#define PIN_LORA_RST    4
#else
#define PIN_LORA_SCK   18
#define PIN_LORA_MISO  19
#define PIN_LORA_MOSI  23
#define PIN_LORA_NSS    4
#define PIN_LORA_DIO0  32
#define PIN_LORA_RST   14
#endif

// ---- radio settings: MUST MATCH the air side (hexa4g_bridge/config.h) -----
#define LORA_FREQ_HZ   433000000UL
#define LORA_SF        9
#define LORA_BW_HZ     125000
#define LORA_CR_DENOM  5
#define LORA_SYNC_WORD 0x12
#define LORA_TX_DBM    17
#define LORA_PREAMBLE  8

static LoraSX1278 lora;
static bool rawMode = false;

static uint32_t pktCount   = 0;
static uint32_t mavFrames  = 0;
static uint32_t lastPktMs  = 0;
static uint32_t bootMs     = 0;

static char   cliBuf[96];
static size_t cliLen = 0;

// ---- little-endian field readers (MAVLink payloads) ------------------------
static uint16_t rdU16(const uint8_t* p) { uint16_t v; memcpy(&v, p, 2); return v; }
static int16_t  rdI16(const uint8_t* p) { int16_t  v; memcpy(&v, p, 2); return v; }
static uint32_t rdU32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
static int32_t  rdI32(const uint8_t* p) { int32_t  v; memcpy(&v, p, 4); return v; }
static float    rdF32(const uint8_t* p) { float    v; memcpy(&v, p, 4); return v; }

static const char* copterModeName(uint32_t m) {
  switch (m) {
    case 0:  return "STABILIZE"; case 1:  return "ACRO";     case 2:  return "ALT_HOLD";
    case 3:  return "AUTO";      case 4:  return "GUIDED";   case 5:  return "LOITER";
    case 6:  return "RTL";       case 7:  return "CIRCLE";   case 9:  return "LAND";
    case 11: return "DRIFT";     case 13: return "SPORT";    case 16: return "POSHOLD";
    case 17: return "BRAKE";     default: return "?";
  }
}

// Decode one MAVLink frame, either framing (already length-checked against
// the packet). MAVLink2 zero-trims trailing zero payload bytes, so the
// payload is restored into a zeroed buffer before field decoding.
static void printMavFrame(const uint8_t* f, size_t frameLen) {
  bool v2 = (f[0] == 0xFD);
  uint8_t wireLen = f[1];
  uint8_t sysid   = v2 ? f[5] : f[3];
  uint32_t msgid32 = v2
    ? ((uint32_t)f[7] | ((uint32_t)f[8] << 8) | ((uint32_t)f[9] << 16))
    : (uint32_t)f[5];
  if (msgid32 > 255) {
    Serial.printf("  msgid %lu (%u B)\r\n", (unsigned long)msgid32, wireLen);
    return;
  }
  uint8_t msgid = (uint8_t)msgid32;

  static uint8_t restored[64];
  memset(restored, 0, sizeof(restored));
  size_t copyN = wireLen < sizeof(restored) ? wireLen : sizeof(restored);
  memcpy(restored, f + (v2 ? 10 : 6), copyN);
  const uint8_t* p = restored;
  // After zero-restore every decoder can assume canonical length.
  uint8_t len = sizeof(restored);
  (void)frameLen;

  switch (msgid) {
    case 0:   // HEARTBEAT
      if (len >= 9) {
        uint32_t mode  = rdU32(p + 0);
        uint8_t  base  = p[6];
        Serial.printf("  HEARTBEAT sys=%u mode=%s %s\r\n", sysid,
                      copterModeName(mode),
                      (base & 0x80) ? "ARMED" : "disarmed");
      }
      break;
    case 1:   // SYS_STATUS
      if (len >= 31) {
        Serial.printf("  BATTERY %.2f V %.1f A %d%%\r\n",
                      rdU16(p + 14) / 1000.0, rdI16(p + 16) / 100.0,
                      (int)(int8_t)p[30]);
      }
      break;
    case 24:  // GPS_RAW_INT
      if (len >= 30) {
        Serial.printf("  GPS fix=%u sats=%u hdop=%.2f\r\n",
                      p[28], p[29], rdU16(p + 20) / 100.0);
      }
      break;
    case 30:  // ATTITUDE
      if (len >= 28) {
        Serial.printf("  ATTITUDE roll=%.1f pitch=%.1f yaw=%.1f deg\r\n",
                      rdF32(p + 4)  * 57.2958, rdF32(p + 8) * 57.2958,
                      rdF32(p + 12) * 57.2958);
      }
      break;
    case 33:  // GLOBAL_POSITION_INT
      if (len >= 28) {
        Serial.printf("  POS lat=%.7f lon=%.7f alt=%.1fm rel=%.1fm hdg=%.1f\r\n",
                      rdI32(p + 4) / 1e7, rdI32(p + 8) / 1e7,
                      rdI32(p + 12) / 1000.0, rdI32(p + 16) / 1000.0,
                      rdU16(p + 26) / 100.0);
      }
      break;
    case 74:  // VFR_HUD
      if (len >= 20) {
        Serial.printf("  VFR gspd=%.1fm/s alt=%.1fm climb=%.1fm/s thr=%u%% hdg=%d\r\n",
                      rdF32(p + 4), rdF32(p + 8), rdF32(p + 12),
                      rdU16(p + 18), rdI16(p + 16));
      }
      break;
    case 253: // STATUSTEXT
      {
        char txt[51];
        memcpy(txt, p + 1, 50);
        txt[50] = '\0';
        Serial.printf("  STATUSTEXT sev=%u: %s\r\n", p[0], txt);
      }
      break;
    default:
      Serial.printf("  msgid %u (%u B)\r\n", msgid, wireLen);
      break;
  }
}

// A received LoRa packet is either an ASCII beacon ("HX4G ...") or a bundle
// of concatenated MAVLink1 frames.
static void handlePacket(const uint8_t* pkt, size_t n, int rssi, float snr) {
  pktCount++;
  lastPktMs = millis();

  bool isMav = (n > 0 && (pkt[0] == 0xFE || pkt[0] == 0xFD));

  if (rawMode) {
    // Raw mode: MAVLink bytes only, verbatim, nothing else on the port.
    if (isMav) Serial.write(pkt, n);
    return;
  }

  Serial.printf("[pkt %lu] %u B rssi=%d dBm snr=%.1f dB\r\n",
                (unsigned long)pktCount, (unsigned)n, rssi, (double)snr);

  if (!isMav) {
    // Beacon / test text: print printable chars.
    char txt[121];
    size_t m = (n < sizeof(txt) - 1) ? n : sizeof(txt) - 1;
    for (size_t i = 0; i < m; i++) {
      txt[i] = (pkt[i] >= 32 && pkt[i] < 127) ? (char)pkt[i] : '.';
    }
    txt[m] = '\0';
    Serial.printf("  text: %s\r\n", txt);
    return;
  }

  // Walk the bundle frame by frame (either framing, mixed is fine).
  size_t i = 0;
  while (i + 8 <= n && (pkt[i] == 0xFE || pkt[i] == 0xFD)) {
    size_t frameLen;
    if (pkt[i] == 0xFE) {
      frameLen = 6 + (size_t)pkt[i + 1] + 2;
    } else {
      if (i + 12 > n) break;                // v2 header doesn't fit
      frameLen = 10 + (size_t)pkt[i + 1] + 2 + ((pkt[i + 2] & 0x01) ? 13 : 0);
    }
    if (i + frameLen > n) break;            // truncated tail -- stop
    mavFrames++;
    printMavFrame(pkt + i, frameLen);
    i += frameLen;
  }
}

// ---- CLI -------------------------------------------------------------------
static void cliHelp() {
  Serial.println("commands: help | status | mode log | mode raw | send <text>");
}

static void cliStatus() {
  Serial.println("---- hexa4g lora ground ----");
  if (!lora.detected()) {
    Serial.printf("  chip    : NOT DETECTED (version reg 0x%02X, want 0x12)\r\n",
                  lora.version());
    return;
  }
  Serial.printf("  chip    : SX1278 ok (v0x%02X)\r\n", lora.version());
  Serial.printf("  radio   : %lu Hz SF%d BW%lu CR4/%d sync 0x%02X\r\n",
                (unsigned long)LORA_FREQ_HZ, (int)LORA_SF,
                (unsigned long)LORA_BW_HZ, (int)LORA_CR_DENOM,
                (unsigned)LORA_SYNC_WORD);
  Serial.printf("  mode    : %s\r\n", rawMode ? "raw (MAVLink passthrough)" : "log");
  Serial.printf("  packets : %lu (%lu mavlink frames), %lu crc errors\r\n",
                (unsigned long)pktCount, (unsigned long)mavFrames,
                (unsigned long)lora.crcErrors());
  if (pktCount > 0) {
    Serial.printf("  last    : %lu s ago, rssi %d dBm snr %.1f dB\r\n",
                  (unsigned long)((millis() - lastPktMs) / 1000),
                  lora.lastRssi(), (double)lora.lastSnr());
  }
  Serial.printf("  uptime  : %lu s\r\n", (unsigned long)((millis() - bootMs) / 1000));
}

static void cliHandleLine(char* line) {
  while (*line == ' ') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "help") == 0) {
    cliHelp();
  } else if (strcmp(line, "status") == 0) {
    cliStatus();
  } else if (strcmp(line, "mode raw") == 0) {
    rawMode = true;   // no banner: the port must stay clean for MP from here
  } else if (strcmp(line, "mode log") == 0) {
    rawMode = false;
    Serial.println("log mode");
  } else if (strncmp(line, "send ", 5) == 0 && strlen(line + 5) > 0) {
    if (lora.send((const uint8_t*)(line + 5), strlen(line + 5))) {
      if (!rawMode) Serial.println("test packet queued");
    } else if (!rawMode) {
      Serial.println("ERROR: radio busy or not detected");
    }
  } else {
    cliHelp();
  }
}

static void cliService() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == '\n') {
      cliBuf[cliLen] = '\0';
      cliHandleLine(cliBuf);
      cliLen = 0;
    } else if (c == '\b' || c == 0x7F) {
      if (cliLen > 0) cliLen--;
    } else if (cliLen < sizeof(cliBuf) - 1) {
      cliBuf[cliLen++] = (char)c;
    }
  }
}

// ---- setup / loop -----------------------------------------------------------
void setup() {
  bootMs = millis();
  Serial.begin(115200);
  delay(50);

  Serial.println();
  Serial.println("===========================================");
  Serial.println(" HEXA4G LoRa ground receiver (Ra-02/SX1278)");
  Serial.println(" type 'help' for commands");
  Serial.println("===========================================");

  LoraSettings ls;
  ls.sck  = PIN_LORA_SCK;  ls.miso = PIN_LORA_MISO; ls.mosi = PIN_LORA_MOSI;
  ls.nss  = PIN_LORA_NSS;  ls.dio0 = PIN_LORA_DIO0; ls.rst  = PIN_LORA_RST;
  ls.freqHz = LORA_FREQ_HZ; ls.sf = LORA_SF; ls.bwHz = LORA_BW_HZ;
  ls.crDenom = LORA_CR_DENOM; ls.syncWord = LORA_SYNC_WORD;
  ls.txDbm = LORA_TX_DBM; ls.preamble = LORA_PREAMBLE;
  if (lora.begin(ls)) {
    Serial.printf("SX1278 up (v0x%02X), listening on %lu Hz SF%d\r\n",
                  lora.version(), (unsigned long)LORA_FREQ_HZ, (int)LORA_SF);
  } else {
    Serial.printf("ERROR: SX1278 not detected (version reg 0x%02X, want 0x12)\r\n",
                  lora.version());
    Serial.println("check wiring/power; will keep retrying every 5 s");
  }
}

void loop() {
  // If the radio was missing at boot (loose wire), keep retrying quietly.
  static uint32_t lastRetryMs = 0;
  if (!lora.detected() && millis() - lastRetryMs >= 5000) {
    lastRetryMs = millis();
    LoraSettings ls;
    ls.sck  = PIN_LORA_SCK;  ls.miso = PIN_LORA_MISO; ls.mosi = PIN_LORA_MOSI;
    ls.nss  = PIN_LORA_NSS;  ls.dio0 = PIN_LORA_DIO0; ls.rst  = PIN_LORA_RST;
    ls.freqHz = LORA_FREQ_HZ; ls.sf = LORA_SF; ls.bwHz = LORA_BW_HZ;
    ls.crDenom = LORA_CR_DENOM; ls.syncWord = LORA_SYNC_WORD;
    ls.txDbm = LORA_TX_DBM; ls.preamble = LORA_PREAMBLE;
    if (lora.begin(ls) && !rawMode) {
      Serial.printf("SX1278 detected on retry (v0x%02X)\r\n", lora.version());
    }
  }

  lora.service();

  uint8_t pkt[LoraSX1278::MAX_PKT];
  int rssi; float snr;
  size_t n = lora.receive(pkt, sizeof(pkt), &rssi, &snr);
  if (n > 0) handlePacket(pkt, n, rssi, snr);

  cliService();
}
