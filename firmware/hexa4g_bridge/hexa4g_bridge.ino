// ===========================================================================
// hexa4g_bridge.ino -- HEXA4G main sketch (builder B1)
//
// Transparent MAVLink bridge:
//   Pixhawk TELEM2 (Serial1, 115200) <-> ESP32 <-> SIM7600G-H (Serial2, AT
//   transparent TCP) <-> relay server.
//
// Targets BOTH ESP32-S3 (N16R8) and classic ESP32 -- board selection and all
// pin/tuning macros come from config.h (owner B3). Modem AT state machine is
// in sim7600.h/.cpp (owner B2); this sketch only consumes its public API.
//
// Design: single fast non-blocking loop(), no FreeRTOS tasks. modem.service()
// is called every iteration and is guaranteed by contract to return in <2 ms
// while connected (it may block up to ~100 ms during connect phases, which is
// acceptable because there is no telemetry flowing then anyway -- the FC ring
// buffer keeps absorbing bytes between service() calls regardless).
//
// ASCII ONLY in this file.
// ===========================================================================

#include <stdarg.h>
#include <string.h>

#include <Preferences.h>
#include "esp_task_wdt.h"

#include "config.h"
#include "sim7600.h"
#include "lora_sx1278.h"

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

static Sim7600     modem;
static ModemConfig cfg;          // runtime config (Preferences-backed)
static Preferences prefs;

// FC -> modem byte ring buffer. Sized by config.h. Static allocation keeps it
// out of the heap (no fragmentation) -- 8 KB in BSS is fine on both targets.
static uint8_t fcRing[FC_RING_SIZE];
static size_t  ringHead  = 0;    // next write index
static size_t  ringTail  = 0;    // next read index
static size_t  ringCount = 0;    // bytes currently buffered

// Scratch buffers for chunked moves. Static (not stack) on purpose: 1460 B on
// the loop task stack every iteration is avoidable cost.
static uint8_t upChunk[MAX_WRITE_CHUNK];   // ring -> modem
static uint8_t downChunk[1024];            // modem -> FC

// Statistics
static uint32_t statBytesUp    = 0;  // FC -> modem (uplink to relay)
static uint32_t statBytesDown  = 0;  // modem -> FC (downlink from relay)
static uint32_t statDropEvents = 0;  // ring overflow events
static uint32_t statDropBytes  = 0;  // bytes discarded by overflow policy

// Rolling capture of the newest FC bytes for the 'fc' CLI diagnostic --
// lets an operator see EXACTLY what arrives on the FC UART (MAVLink vs
// u-blox vs baud garbage) without a logic analyzer.
static uint8_t  fcDbg[64];
static size_t   fcDbgPos   = 0;
static uint32_t fcTotalRx  = 0;
static uint32_t fcBaudUsed = 0;      // actual FC baud after the boot scan

// Timers
static uint32_t lastFlushMs = 0;     // uplink pacing
static uint32_t lastStatsMs = 0;     // 10 s periodic stats line
static uint32_t bootMs      = 0;

// State-change tracking for logging / LED
static ModemState lastLoggedState = M_POWERUP;
static bool       lastConnected   = false;

// ---------------------------------------------------------------------------
// Dual console. S3 devkits have TWO USB-C connectors: native USB (Serial =
// USB CDC, because CDCOnBoot=cdc) and a CH34x UART bridge on UART0
// (Serial0). The operator may plug either one, so logs go to both and the
// CLI listens on both. On classic ESP32 UART0 IS Serial -- single console.
// ---------------------------------------------------------------------------
#if defined(CONFIG_IDF_TARGET_ESP32S3)
class DualConsole : public Print {
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    Serial0.write(c);
    return 1;
  }
  size_t write(const uint8_t* b, size_t n) override {
    Serial.write(b, n);
    Serial0.write(b, n);
    return n;
  }
};
static DualConsole Con;
static const int NUM_CONSOLES = 2;
#else
static Print& Con = Serial;
static const int NUM_CONSOLES = 1;
#endif

// CLI line buffers (one per console so interleaved typing cannot mix lines)
static char   cliBuf[2][128];
static size_t cliLen[2] = {0, 0};

// ---------------------------------------------------------------------------
// LoRa backup link (Ra-02 / SX1278) -- MAVLink tee, parser half.
//
// A read-only TEE of the FC downlink: a lightweight MAVLink1 parser watches
// the FC->modem byte stream, CRC-validates selected messages, rate-limits
// them, and bundles them into one LoRa packet every LORA_BUNDLE_MS. The 4G
// path is completely unaffected (the tee never consumes bytes), and nothing
// received over LoRa is EVER injected toward the FC -- backup telemetry is
// downlink-only by design.
// ---------------------------------------------------------------------------

// Messages worth having when the 4G link is down, with their MAVLink1
// crc_extra seeds (needed to validate frames) and per-message minimum
// send intervals (airtime budget).
struct MavTeeRule { uint8_t msgid; uint8_t crcExtra; uint16_t minIntervalMs; uint32_t lastMs; };
static MavTeeRule mavTeeRules[] = {
  {   0,  50,  1800, 0 },   // HEARTBEAT (must beat the GCS 5 s link-lost timer)
  {   1, 124,  9000, 0 },   // SYS_STATUS (battery)
  {  24,  24,  9000, 0 },   // GPS_RAW_INT (fix/sats)
  {  30,  39,  9000, 0 },   // ATTITUDE
  {  33, 104,  4500, 0 },   // GLOBAL_POSITION_INT
  {  74,  20,  9000, 0 },   // VFR_HUD
  { 253,  83,     0, 0 },   // STATUSTEXT (rare, always forward)
};

// The tee accepts BOTH MAVLink framings (Pixhawk 6C emits MAVLink2):
//   v1: FE len seq sys comp msgid payload[len] ck1 ck2               (6+len+2)
//   v2: FD len incflags cmpflags seq sys comp msgid[3] payload[len]
//       ck1 ck2 [signature 13 B if incflags bit0]                    (10+len+2+sig)
static const size_t MAV_MAX_FRAME = 10 + 255 + 2 + 13;
static uint8_t mavFrame[MAV_MAX_FRAME];
static size_t  mavPos     = 0;   // bytes collected of the current frame
static size_t  mavNeed    = 0;   // total frame size once the header is known

// Outgoing LoRa bundle (concatenated raw MAVLink frames)
static uint8_t  loraBundle[LORA_BUNDLE_MAX];
static size_t   loraBundleLen  = 0;
static uint32_t loraBundleMs   = 0;   // last bundle send
static uint32_t loraBeaconMs   = 0;   // last beacon send
static uint32_t lastFcMavMs    = 0;   // last VALID FC MAVLink frame seen
static uint32_t statTeeFrames  = 0;   // frames copied into bundles
static uint32_t statTeeDropped = 0;   // frames dropped (bundle full)

// MAVLink X25 checksum (CRC-16/MCRF4XX), one byte at a time.
static void mavCrcAccumulate(uint8_t b, uint16_t* crc) {
  uint8_t tmp = b ^ (uint8_t)(*crc & 0xFF);
  tmp ^= (uint8_t)(tmp << 4);
  *crc = (*crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4);
}

// A complete, CRC-valid frame: apply the accept-list + rate limit, then
// append to the pending bundle (either framing, forwarded verbatim).
static void mavTeeAccept(uint8_t msgid, const uint8_t* frame, size_t frameLen) {
  lastFcMavMs = millis();

  MavTeeRule* rule = NULL;
  for (size_t i = 0; i < sizeof(mavTeeRules) / sizeof(mavTeeRules[0]); i++) {
    if (mavTeeRules[i].msgid == msgid) { rule = &mavTeeRules[i]; break; }
  }
  if (!rule) return;

  uint32_t now = millis();
  if (rule->minIntervalMs > 0 && rule->lastMs != 0 &&
      (now - rule->lastMs) < rule->minIntervalMs) {
    return;
  }
  if (loraBundleLen + frameLen > sizeof(loraBundle)) {
    statTeeDropped++;
    return;
  }
  memcpy(loraBundle + loraBundleLen, frame, frameLen);
  loraBundleLen += frameLen;
  rule->lastMs = now;
  statTeeFrames++;
}

// Validate one complete frame (either framing) against the accept-list CRC
// seeds. Returns the msgid on success, -1 otherwise. Shared by the tee and
// the boot-time FC baud scan.
static int mavCheckFrame(const uint8_t* f, size_t need) {
  bool v2 = (f[0] == 0xFD);
  size_t hdr = v2 ? 10 : 6;
  size_t payloadLen = f[1];
  uint32_t msgid32 = v2
    ? ((uint32_t)f[7] | ((uint32_t)f[8] << 8) | ((uint32_t)f[9] << 16))
    : (uint32_t)f[5];
  if (msgid32 > 255) return -1;
  (void)need;

  const MavTeeRule* rule = NULL;
  for (size_t r = 0; r < sizeof(mavTeeRules) / sizeof(mavTeeRules[0]); r++) {
    if (mavTeeRules[r].msgid == (uint8_t)msgid32) { rule = &mavTeeRules[r]; break; }
  }
  if (!rule) return -1;

  uint16_t crc = 0xFFFF;
  for (size_t k = 1; k < hdr + payloadLen; k++) mavCrcAccumulate(f[k], &crc);
  mavCrcAccumulate(rule->crcExtra, &crc);
  uint16_t rxCrc = (uint16_t)f[hdr + payloadLen] |
                   ((uint16_t)f[hdr + payloadLen + 1] << 8);
  return (crc == rxCrc) ? (int)msgid32 : -1;
}

// Feed raw FC bytes. Resynchronizes on 0xFE (v1) or 0xFD (v2); CRC (with
// per-msgid crc_extra) rejects garbage so line noise can never reach the
// LoRa air. Signed v2 frames are verified over the pre-signature region.
static void mavTeeFeed(const uint8_t* data, size_t n) {
  for (size_t i = 0; i < n; i++) {
    uint8_t c = data[i];
    if (mavPos == 0) {
      if (c != 0xFE && c != 0xFD) continue;  // hunt for either STX
      mavFrame[mavPos++] = c;
      mavNeed = 0;
      continue;
    }
    mavFrame[mavPos++] = c;

    bool v2 = (mavFrame[0] == 0xFD);
    if (mavNeed == 0) {
      if (!v2 && mavPos >= 2) {
        mavNeed = 6 + (size_t)mavFrame[1] + 2;
      } else if (v2 && mavPos >= 3) {        // need len AND incompat flags
        mavNeed = 10 + (size_t)mavFrame[1] + 2 + ((mavFrame[2] & 0x01) ? 13 : 0);
      }
    }

    if (mavNeed > 0 && mavPos >= mavNeed) {
      int msgid = mavCheckFrame(mavFrame, mavNeed);
      if (msgid >= 0) mavTeeAccept((uint8_t)msgid, mavFrame, mavNeed);
      // Unlisted msgids: valid traffic for the 4G pipe, just not tee'd.
      mavPos = 0;
      mavNeed = 0;
    }
  }
}

// ---------------------------------------------------------------------------
// Boot-time FC baud scan. Wiring mistakes and per-port FC defaults make the
// actual TELEM baud unpredictable; instead of bricking the link, listen on
// each candidate until a CRC-valid MAVLink frame appears (a HEARTBEAT comes
// at least once per second, so 1.4 s per candidate suffices). Returns the
// detected baud, or 0 when the FC is silent/garbled on every candidate.
// ---------------------------------------------------------------------------
static uint32_t fcDetectBaud() {
  static const uint32_t cand[] = {115200, 57600, 230400, 460800, 921600, 38400};
  uint8_t frame[MAV_MAX_FRAME];

  for (size_t b = 0; b < sizeof(cand) / sizeof(cand[0]); b++) {
    Serial1.updateBaudRate(cand[b]);
    delay(20);
    while (Serial1.available() > 0) Serial1.read();   // drop stale garbage

    size_t pos = 0, need = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 1400) {
      int c = Serial1.read();
      if (c < 0) { delay(1); continue; }
      if (pos == 0) {
        if (c != 0xFE && c != 0xFD) continue;
        frame[pos++] = (uint8_t)c;
        need = 0;
        continue;
      }
      frame[pos++] = (uint8_t)c;
      bool v2 = (frame[0] == 0xFD);
      if (need == 0) {
        if (!v2 && pos >= 2) need = 6 + (size_t)frame[1] + 2;
        else if (v2 && pos >= 3) need = 10 + (size_t)frame[1] + 2 + ((frame[2] & 0x01) ? 13 : 0);
      }
      if (need > 0 && pos >= need) {
        if (mavCheckFrame(frame, need) >= 0) return cand[b];
        pos = 0;
        need = 0;
      }
    }
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Logging helper -- every console line gets a millis() timestamp so the USB
// log can be correlated with relay-side logs.
// ---------------------------------------------------------------------------
static void logLine(const char* msg) {
  Con.printf("[%10lu] %s\r\n", (unsigned long)millis(), msg);
}

static void logf(const char* fmt, ...) {
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logLine(buf);
}

// ---------------------------------------------------------------------------
// LoRa radio + bundle scheduler (data/parser half lives above with the other
// buffers; this half needs logf/modem and therefore sits below them).
// ---------------------------------------------------------------------------

static LoraSX1278 lora;

// Bundle flush + no-FC beacon + inbound logging. Called every loop().
static void loraLinkService() {
  if (!lora.detected()) return;
  lora.service();

  uint32_t now = millis();

  // Send the pending bundle on cadence (or early if it grew big).
  if (loraBundleLen > 0 && !lora.txBusy() &&
      ((now - loraBundleMs) >= LORA_BUNDLE_MS ||
       loraBundleLen >= LORA_BUNDLE_FLUSH)) {
    if (lora.send(loraBundle, loraBundleLen)) {
      loraBundleLen = 0;
      loraBundleMs  = now;
    }
  }

  // Bench beacon: only when the FC has been silent (no valid MAVLink) so it
  // never competes with real telemetry for airtime.
  if ((now - lastFcMavMs) >= LORA_FC_QUIET_MS &&
      (now - loraBeaconMs) >= LORA_BEACON_MS &&
      loraBundleLen == 0 && !lora.txBusy()) {
    char b[96];
    snprintf(b, sizeof(b), "HX4G up=%lus modem=%s csq=%d loratx=%lu",
             (unsigned long)((now - bootMs) / 1000), modem.stateName(),
             modem.rssi(), (unsigned long)lora.txCount());
    if (lora.send((const uint8_t*)b, strlen(b))) loraBeaconMs = now;
  }

  // Anything received is logged only -- NEVER forwarded to the FC.
  uint8_t rx[LoraSX1278::MAX_PKT];
  int rssi; float snr;
  size_t n = lora.receive(rx, sizeof(rx), &rssi, &snr);
  if (n > 0) {
    char shown[61];
    size_t m = (n < sizeof(shown) - 1) ? n : sizeof(shown) - 1;
    for (size_t i = 0; i < m; i++) {
      shown[i] = (rx[i] >= 32 && rx[i] < 127) ? (char)rx[i] : '.';
    }
    shown[m] = '\0';
    logf("LoRa RX %uB rssi=%d snr=%.1f: %s", (unsigned)n, rssi, (double)snr, shown);
  }
}

// ---------------------------------------------------------------------------
// Persistent config (Preferences namespace "hexa4g")
// ---------------------------------------------------------------------------

static void configDefaults() {
  cfg.apn   = DEFAULT_APN;
  cfg.host  = DEFAULT_SERVER_HOST;
  cfg.port  = DEFAULT_SERVER_PORT;
  cfg.token = DEFAULT_TOKEN;
}

static void configLoad() {
  configDefaults();
  // Read-only open; if the namespace does not exist yet this simply leaves
  // the compiled-in defaults in place.
  if (prefs.begin("hexa4g", true)) {
    cfg.host  = prefs.getString("host",  cfg.host);
    cfg.port  = (uint16_t)prefs.getUShort("port", cfg.port);
    cfg.apn   = prefs.getString("apn",   cfg.apn);
    cfg.token = prefs.getString("token", cfg.token);
    prefs.end();
  }
}

static void configSave() {
  if (!prefs.begin("hexa4g", false)) {
    logLine("ERROR: Preferences open failed, not saved");
    return;
  }
  prefs.putString("host",  cfg.host);
  prefs.putUShort("port",  cfg.port);
  prefs.putString("apn",   cfg.apn);
  prefs.putString("token", cfg.token);
  prefs.end();
  logLine("config saved to flash (namespace hexa4g)");
}

static void configClearStored() {
  if (prefs.begin("hexa4g", false)) {
    prefs.clear();
    prefs.end();
  }
}

// ---------------------------------------------------------------------------
// FC ring buffer
// Overflow policy per spec: drop the OLDEST 25% of the ring so the freshest
// telemetry survives a long modem outage and reconnects show current state.
// ---------------------------------------------------------------------------

static void ringDropOldest() {
  size_t dropN = FC_RING_SIZE / 4;
  if (dropN > ringCount) dropN = ringCount;
  ringTail   = (ringTail + dropN) % FC_RING_SIZE;
  ringCount -= dropN;
  statDropEvents++;
  statDropBytes += dropN;
}

static void ringPush(const uint8_t* data, size_t n) {
  for (size_t i = 0; i < n; i++) {
    if (ringCount >= FC_RING_SIZE) {
      ringDropOldest();
    }
    fcRing[ringHead] = data[i];
    ringHead = (ringHead + 1) % FC_RING_SIZE;
    ringCount++;
  }
}

// Copy up to maxn buffered bytes into dst WITHOUT consuming them. Returns the
// number copied. Consumption is separate (ringConsume) because writeData may
// accept fewer bytes than offered -- we only consume what the modem took.
static size_t ringPeek(uint8_t* dst, size_t maxn) {
  size_t n = (ringCount < maxn) ? ringCount : maxn;
  size_t t = ringTail;
  for (size_t i = 0; i < n; i++) {
    dst[i] = fcRing[t];
    t = (t + 1) % FC_RING_SIZE;
  }
  return n;
}

static void ringConsume(size_t n) {
  if (n > ringCount) n = ringCount;
  ringTail   = (ringTail + n) % FC_RING_SIZE;
  ringCount -= n;
}

// ---------------------------------------------------------------------------
// Status LED
// RGB path (S3 devkit WS2812 on RGB_BUILTIN): color per modem phase.
// Plain LED fallback: solid=connected, fast 5 Hz=connecting, slow 1 Hz=error.
// ---------------------------------------------------------------------------

static void ledUpdate() {
  ModemState st = modem.state();

#ifdef RGB_BUILTIN
  // Modest brightness so the LED is readable, not blinding, on the bench.
  switch (st) {
    case M_POWERUP:
    case M_WAIT_BOOT:
    case M_CHECK_SIM:
    case M_HARD_RESET:
      rgbLedWrite(RGB_BUILTIN, 48, 0, 0);    // red: modem init / no SIM
      break;
    case M_WAIT_NET:
    case M_PDP_CONFIG:
      rgbLedWrite(RGB_BUILTIN, 48, 32, 0);   // yellow: registering
      break;
    case M_NETOPEN:
    case M_CONNECTING:
      rgbLedWrite(RGB_BUILTIN, 0, 0, 48);    // blue: connecting
      break;
    case M_CONNECTED:
      rgbLedWrite(RGB_BUILTIN, 0, 48, 0);    // green: connected
      break;
    case M_BACKOFF:
    default:
      rgbLedWrite(RGB_BUILTIN, 40, 0, 40);   // purple: backoff
      break;
  }
#else
  if (PIN_STATUS_LED < 0) return;
  uint32_t now = millis();
  bool on;
  if (st == M_CONNECTED) {
    on = true;                               // solid
  } else if (st == M_WAIT_NET || st == M_PDP_CONFIG ||
             st == M_NETOPEN  || st == M_CONNECTING) {
    on = ((now / 100) % 2) == 0;             // fast 5 Hz: connecting
  } else {
    on = ((now / 500) % 2) == 0;             // slow 1 Hz: error / backoff
  }
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
#endif
}

// ---------------------------------------------------------------------------
// Config CLI on USB serial. Line-based, space-separated. Commands:
//   show | status | set host <h> | set port <n> | set apn <a> | set token <t>
//   save | defaults | reboot
// ---------------------------------------------------------------------------

static void cliShow() {
  Con.println("---- config ----");
  Con.printf("  host  : %s\r\n", cfg.host.c_str());
  Con.printf("  port  : %u\r\n", (unsigned)cfg.port);
  Con.printf("  apn   : %s\r\n", cfg.apn.c_str());
  Con.printf("  token : %s\r\n", cfg.token.c_str());
  Con.println("  (changes take effect after 'save' + 'reboot')");
}

static void cliStatus() {
  uint32_t up = (millis() - bootMs) / 1000;
  Con.println("---- status ----");
  Con.printf("  state     : %s%s\r\n", modem.stateName(),
                modem.connected() ? " (link up)" : "");
  Con.printf("  rssi      : %d (AT+CSQ raw 0-31, -1 unknown)\r\n", modem.rssi());
  Con.printf("  uptime    : %lu s\r\n", (unsigned long)up);
  Con.printf("  bytes up  : %lu (FC -> relay)\r\n", (unsigned long)statBytesUp);
  Con.printf("  bytes down: %lu (relay -> FC)\r\n", (unsigned long)statBytesDown);
  Con.printf("  ring      : %u/%u buffered, drops %lu events / %lu bytes\r\n",
                (unsigned)ringCount, (unsigned)FC_RING_SIZE,
                (unsigned long)statDropEvents, (unsigned long)statDropBytes);
  Con.printf("  reconnects: %lu\r\n", (unsigned long)modem.reconnectCount());
  if (lora.detected()) {
    Con.printf("  lora      : up, tx %lu / rx %lu pkts, last rssi %d\r\n",
                  (unsigned long)lora.txCount(), (unsigned long)lora.rxCount(),
                  lora.lastRssi());
  } else {
    Con.println("  lora      : NOT DETECTED");
  }
}

static void cliLora() {
  Con.println("---- lora ----");
  if (!lora.detected()) {
    Con.printf("  chip      : NOT DETECTED (version reg 0x%02X, want 0x12)\r\n",
                  lora.version());
    Con.println("  check SCK=13 MISO=11 MOSI=12 NSS=10 RST=4 wiring + 3V3 supply");
    return;
  }
  Con.printf("  chip      : SX1278 ok (version 0x%02X)\r\n", lora.version());
  Con.printf("  radio     : %lu Hz SF%d BW%lu CR4/%d sync 0x%02X %d dBm\r\n",
                (unsigned long)LORA_FREQ_HZ, (int)LORA_SF,
                (unsigned long)LORA_BW_HZ, (int)LORA_CR_DENOM,
                (unsigned)LORA_SYNC_WORD, (int)LORA_TX_DBM);
  Con.printf("  tx        : %lu pkts%s\r\n", (unsigned long)lora.txCount(),
                lora.txBusy() ? " (one in flight)" : "");
  Con.printf("  rx        : %lu pkts, %lu crc errors, last rssi %d snr %.1f\r\n",
                (unsigned long)lora.rxCount(), (unsigned long)lora.crcErrors(),
                lora.lastRssi(), (double)lora.lastSnr());
  Con.printf("  tee       : %lu frames bundled, %lu dropped, %u B pending\r\n",
                (unsigned long)statTeeFrames, (unsigned long)statTeeDropped,
                (unsigned)loraBundleLen);
}

static void cliHelp() {
  Con.println("commands: show | status | lora | lora send <text> |");
  Con.println("          set host <h> | set port <n> | set apn <a> |");
  Con.println("          set token <t> | save | defaults | reboot");
}

static void cliHandleLine(char* line) {
  // Trim leading spaces and trailing CR/whitespace.
  while (*line == ' ') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "show") == 0) {
    cliShow();
  } else if (strcmp(line, "status") == 0) {
    cliStatus();
  } else if (strcmp(line, "fc") == 0) {
    Con.printf("---- fc uart ----\r\n");
    Con.printf("  baud      : %lu\r\n", (unsigned long)fcBaudUsed);
    Con.printf("  total rx  : %lu bytes\r\n", (unsigned long)fcTotalRx);
    Con.printf("  tee       : %lu CRC-valid MAVLink frames, %lu dropped\r\n",
               (unsigned long)statTeeFrames, (unsigned long)statTeeDropped);
    Con.printf("  last %u B : ", (unsigned)sizeof(fcDbg));
    for (size_t k = 0; k < sizeof(fcDbg); k++) {
      Con.printf("%02X ", fcDbg[(fcDbgPos + k) % sizeof(fcDbg)]);
    }
    Con.printf("\r\n");
  } else if (strcmp(line, "lora") == 0) {
    cliLora();
  } else if (strncmp(line, "lora send ", 10) == 0 && strlen(line + 10) > 0) {
    const char* msg = line + 10;
    if (!lora.detected()) {
      logLine("ERROR: lora not detected");
    } else if (lora.send((const uint8_t*)msg, strlen(msg))) {
      logf("lora test packet queued (%u B)", (unsigned)strlen(msg));
    } else {
      logLine("ERROR: lora busy, try again");
    }
  } else if (strcmp(line, "save") == 0) {
    configSave();
  } else if (strcmp(line, "defaults") == 0) {
    configClearStored();
    configDefaults();
    logLine("config reset to compiled defaults (stored copy cleared); 'reboot' to apply");
  } else if (strcmp(line, "reboot") == 0) {
    logLine("rebooting...");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else if (strncmp(line, "set ", 4) == 0) {
    char* rest = line + 4;
    while (*rest == ' ') rest++;
    if (strncmp(rest, "host ", 5) == 0 && strlen(rest + 5) > 0) {
      cfg.host = String(rest + 5);
      logf("host = %s ('save' + 'reboot' to apply)", cfg.host.c_str());
    } else if (strncmp(rest, "port ", 5) == 0) {
      long p = atol(rest + 5);
      if (p >= 1 && p <= 65535) {
        cfg.port = (uint16_t)p;
        logf("port = %u ('save' + 'reboot' to apply)", (unsigned)cfg.port);
      } else {
        logLine("ERROR: port must be 1..65535");
      }
    } else if (strncmp(rest, "apn ", 4) == 0 && strlen(rest + 4) > 0) {
      cfg.apn = String(rest + 4);
      logf("apn = %s ('save' + 'reboot' to apply)", cfg.apn.c_str());
    } else if (strncmp(rest, "token ", 6) == 0 && strlen(rest + 6) > 0) {
      cfg.token = String(rest + 6);
      logLine("token updated ('save' + 'reboot' to apply)");
    } else {
      cliHelp();
    }
  } else {
    cliHelp();
  }
}

static void cliPump(Stream& s, int idx) {
  while (s.available() > 0) {
    int c = s.read();
    if (c < 0) break;
    if (c == '\n') {
      cliBuf[idx][cliLen[idx]] = '\0';
      cliHandleLine(cliBuf[idx]);
      cliLen[idx] = 0;
    } else if (c == '\b' || c == 0x7F) {           // backspace friendliness
      if (cliLen[idx] > 0) cliLen[idx]--;
    } else if (cliLen[idx] < sizeof(cliBuf[idx]) - 1) {
      cliBuf[idx][cliLen[idx]++] = (char)c;
    }
    // Overlong lines silently truncate; the '\n' still terminates them.
  }
}

static void cliService() {
  cliPump(Serial, 0);
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  cliPump(Serial0, 1);
#endif
}

// ---------------------------------------------------------------------------
// Bridge data movers
// ---------------------------------------------------------------------------

// FC -> ring. Runs unconditionally: while the modem is down the ring keeps
// filling and the drop-oldest policy retains the freshest telemetry, so the
// first bytes after a reconnect are current vehicle state, not stale history.
static void pumpFcToRing() {
  int avail = Serial1.available();
  while (avail > 0) {
    uint8_t tmp[256];
    size_t n = (size_t)avail;
    if (n > sizeof(tmp)) n = sizeof(tmp);
    size_t got = Serial1.read(tmp, n);
    if (got == 0) break;
    ringPush(tmp, got);
    mavTeeFeed(tmp, got);   // LoRa backup tee (never consumes, 4G unaffected)
    for (size_t k = 0; k < got; k++) {          // 'fc' diagnostic capture
      fcDbg[fcDbgPos] = tmp[k];
      fcDbgPos = (fcDbgPos + 1) % sizeof(fcDbg);
    }
    fcTotalRx += got;
    avail -= (int)got;
  }
}

// Ring -> modem, paced. Flush when FLUSH_INTERVAL_MS elapsed with anything
// pending, or immediately once FLUSH_THRESHOLD bytes accumulate. Chunks are
// capped at MAX_WRITE_CHUNK (one TCP MSS) to work around undocumented modem
// coalescing behavior; a few chunks per loop keeps loop latency bounded.
static void pumpRingToModem() {
  if (!modem.connected() || ringCount == 0) return;

  uint32_t now = millis();
  bool timeDue      = (now - lastFlushMs) >= FLUSH_INTERVAL_MS;
  bool thresholdDue = ringCount >= FLUSH_THRESHOLD;
  if (!timeDue && !thresholdDue) return;

  for (int i = 0; i < 4 && ringCount > 0; i++) {
    size_t n = ringPeek(upChunk, MAX_WRITE_CHUNK);
    size_t written = modem.writeData(upChunk, n);
    ringConsume(written);
    statBytesUp += written;
    if (written < n) break;   // modem path saturated -- retry next loop
  }
  lastFlushMs = now;
}

// Modem -> FC, guarded by the FC UART TX buffer so a stalled/unwired FC line
// can never block the loop. Bytes we cannot take now stay queued inside the
// driver/UART buffer and are drained next iteration.
static void pumpModemToFc() {
  if (!modem.connected()) return;

  for (int i = 0; i < 4; i++) {
    int room = Serial1.availableForWrite();
    if (room <= 0) break;
    size_t want = (size_t)room;
    if (want > sizeof(downChunk)) want = sizeof(downChunk);
    size_t got = modem.readData(downChunk, want);
    if (got == 0) break;
    Serial1.write(downChunk, got);
    statBytesDown += got;
  }
}

// ---------------------------------------------------------------------------
// Periodic logging
// ---------------------------------------------------------------------------

static void serviceLogging() {
  // Modem state transitions
  ModemState st = modem.state();
  if (st != lastLoggedState) {
    logf("modem state: %s", modem.stateName());
    lastLoggedState = st;
  }

  // Link up/down edges
  bool conn = modem.connected();
  if (conn != lastConnected) {
    if (conn) {
      logf("LINK UP: %s:%u (reconnects=%lu)", cfg.host.c_str(),
           (unsigned)cfg.port, (unsigned long)modem.reconnectCount());
    } else {
      logLine("LINK DOWN");
    }
    lastConnected = conn;
  }

  // 10 s stats line
  uint32_t now = millis();
  if (now - lastStatsMs >= 10000) {
    lastStatsMs = now;
    logf("stats: state=%s rssi=%d up=%lu down=%lu ring=%u drops=%lu reconn=%lu",
         modem.stateName(), modem.rssi(),
         (unsigned long)statBytesUp, (unsigned long)statBytesDown,
         (unsigned)ringCount, (unsigned long)statDropBytes,
         (unsigned long)modem.reconnectCount());
  }
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------

void setup() {
  bootMs = millis();

  // --- USB console(s) ---
  Serial.begin(115200);
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  Serial0.begin(115200);   // UART0 -> onboard CH34x USB bridge (2nd USB-C)
#endif
  // Do not block waiting for a host: in flight there is no USB attached.
  delay(50);

  Con.println();
  Con.println("===========================================");
  Con.println(" HEXA4G bridge  (Pixhawk <-> SIM7600 <-> 4G)");
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  Con.println(" board: ESP32-S3");
#else
  Con.println(" board: ESP32 (classic)");
#endif
  Con.println(" type 'show' / 'status' for CLI");
  Con.println("===========================================");

  // --- persistent config ---
  configLoad();
  cliShow();

  // --- status LED ---
#ifndef RGB_BUILTIN
  if (PIN_STATUS_LED >= 0) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
  }
#endif

  // --- FC UART (Serial1) ---
  // setRxBufferSize MUST precede begin() or it is ignored by the driver.
  Serial1.setRxBufferSize(UART_RX_BUF);
  Serial1.begin(FC_BAUD, SERIAL_8N1, PIN_FC_RX, PIN_FC_TX);

  // Auto-baud: lock onto whatever the FC is actually sending (see
  // fcDetectBaud). Falls back to the compiled default when the FC is silent
  // (e.g. bench-testing the modem path with no Pixhawk attached).
  logLine("fc uart: scanning baud (up to ~9 s)...");
  fcBaudUsed = fcDetectBaud();
  if (fcBaudUsed != 0) {
    Serial1.updateBaudRate(fcBaudUsed);
    logf("fc uart: MAVLink detected at %lu baud", (unsigned long)fcBaudUsed);
  } else {
    Serial1.updateBaudRate(FC_BAUD);
    fcBaudUsed = FC_BAUD;
    logf("fc uart: no MAVLink seen on any baud -- using default %lu", (unsigned long)fcBaudUsed);
  }

  // --- modem UART (Serial2) ---
  Serial2.setRxBufferSize(UART_RX_BUF);
  Serial2.begin(MODEM_BAUD, SERIAL_8N1, PIN_MODEM_RX, PIN_MODEM_TX);

  // --- modem driver ---
  modem.begin(&Serial2, cfg, PIN_MODEM_DTR, PIN_MODEM_PWRKEY);
  logf("modem driver started, target %s:%u apn=%s",
       cfg.host.c_str(), (unsigned)cfg.port, cfg.apn.c_str());

  // --- LoRa backup radio (Ra-02 / SX1278) ---
  // Failure is non-fatal by design: the 4G bridge must come up even with the
  // backup radio unwired or dead.
  LoraSettings ls;
  ls.sck  = PIN_LORA_SCK;  ls.miso = PIN_LORA_MISO; ls.mosi = PIN_LORA_MOSI;
  ls.nss  = PIN_LORA_NSS;  ls.dio0 = PIN_LORA_DIO0; ls.rst  = PIN_LORA_RST;
  ls.freqHz = LORA_FREQ_HZ; ls.sf = LORA_SF; ls.bwHz = LORA_BW_HZ;
  ls.crDenom = LORA_CR_DENOM; ls.syncWord = LORA_SYNC_WORD;
  ls.txDbm = LORA_TX_DBM; ls.preamble = LORA_PREAMBLE;
  if (lora.begin(ls)) {
    logf("lora backup radio up: SX1278 v0x%02X, %lu Hz SF%d",
         lora.version(), (unsigned long)LORA_FREQ_HZ, (int)LORA_SF);
  } else {
    logf("WARNING: lora radio NOT detected (version reg 0x%02X, want 0x12) "
         "-- 4G bridge continues without backup link", lora.version());
  }

  // --- task watchdog (esp_task_wdt v3 API) ---
  // The Arduino core may have already initialized the TWDT; in that case
  // esp_task_wdt_init returns ESP_ERR_INVALID_STATE and we reconfigure
  // instead. trigger_panic=true so a wedged loop reboots the bridge -- in the
  // air a reboot + auto-reconnect beats a silent hang.
  esp_task_wdt_config_t wdtCfg;
  memset(&wdtCfg, 0, sizeof(wdtCfg));
  wdtCfg.timeout_ms    = (uint32_t)WDT_TIMEOUT_S * 1000U;
  wdtCfg.idle_core_mask = 0;    // do not watch idle tasks, only ours
  wdtCfg.trigger_panic = true;
  esp_err_t werr = esp_task_wdt_init(&wdtCfg);
  if (werr == ESP_ERR_INVALID_STATE) {
    werr = esp_task_wdt_reconfigure(&wdtCfg);
  }
  if (werr == ESP_OK) {
    esp_task_wdt_add(NULL);     // watch the current (loop) task
    logf("watchdog armed: %d s", (int)WDT_TIMEOUT_S);
  } else {
    logf("WARNING: watchdog init failed (err %d)", (int)werr);
  }

  lastFlushMs = millis();
  lastStatsMs = millis();
  lastLoggedState = modem.state();
  lastConnected   = modem.connected();
}

void loop() {
  esp_task_wdt_reset();

  // 1. Drive the modem AT/connection state machine.
  modem.service();

  // 2. Always absorb FC telemetry into the ring (even while disconnected).
  pumpFcToRing();

  // 3. Uplink: paced ring flush toward the relay.
  pumpRingToModem();

  // 4. Downlink: relay/GCS bytes back to the FC.
  pumpModemToFc();

  // 5. LoRa backup link: radio IRQ polling, bundle flush, beacon.
  loraLinkService();

  // 6. Operator console.
  cliService();

  // 7. Housekeeping.
  ledUpdate();
  serviceLogging();
}
