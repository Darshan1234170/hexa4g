// ===========================================================================
// config.h -- HEXA4G bridge compile-time configuration (owner: B3)
//
// Consumed by hexa4g_bridge.ino (B1) and sim7600.h/.cpp (B2).
// Macro NAMES are a contract -- do not rename. Values may be tuned here.
//
// One firmware, two boards. Board selection is automatic at compile time:
//   - ESP32-S3 N16R8 (primary)   -> CONFIG_IDF_TARGET_ESP32S3 defined by core
//   - classic ESP32 (fallback)   -> anything else
//
// !!! HARD RULES (read before touching a wire) !!!
//   1. NEVER use Pixhawk TELEM2 pin 1 (5V) to power anything here. The
//      Pixhawk rail cannot source SIM7600 LTE TX bursts (~2 A) and will
//      brown-out mid-flight. Use a dedicated 5V/3A BEC for modem + ESP32.
//   2. NEVER power the SIM7600 from USB, from the Pixhawk, or from the
//      ESP32 3V3 regulator. Undersized supplies reset the modem exactly
//      at network registration and it looks like a firmware bug.
//   3. LEVEL CHECK: the SIM7600 module UART is natively 1.8V. Most breakout
//      boards level-shift to 3.3V, but not all. Before wiring, power the
//      breakout and measure its idle TXD pin with a multimeter:
//        ~3.3V -> safe to connect ESP32 directly
//        ~1.8V -> you MUST add a level shifter (e.g. TXB0108); a direct
//                 3.3V ESP32 TX into a 1.8V modem RX can damage the modem.
// ===========================================================================

#ifndef HEXA4G_CONFIG_H
#define HEXA4G_CONFIG_H

// ---------------------------------------------------------------------------
// Pin maps
// ---------------------------------------------------------------------------
// Convention: PIN_FC_RX / PIN_MODEM_RX are the ESP32 pins that RECEIVE data
// (they connect to the peer's TX line), PIN_FC_TX / PIN_MODEM_TX are the
// ESP32 pins that TRANSMIT (they connect to the peer's RX line).
//
// PIN_MODEM_DTR and PIN_MODEM_PWRKEY are OPTIONAL wires. If you leave one
// unwired, set the macro to -1 and the firmware degrades gracefully:
//   DTR    = -1 -> data-mode escape falls back to "+++" guard-time sequence
//   PWRKEY = -1 -> reconnect ladder skips the hardware power-cycle rung

#if defined(CONFIG_IDF_TARGET_ESP32S3)

// ----- ESP32-S3 (N16R8: 16MB flash, 8MB octal PSRAM) -----------------------
// Pin selection rationale for the S3:
//   - GPIO35..37 are CLAIMED by octal (OPI) PSRAM on N16R8 modules: never
//     usable. GPIO26..32 belong to the SPI flash. All avoided here.
//   - Strapping pins GPIO0, GPIO3, GPIO45, GPIO46 avoided entirely so that
//     attached wiring can never disturb boot mode / voltage selection.
//   - GPIO19/20 are the native USB D-/D+ (USB CDC console): left free.
//   - GPIO43/44 are UART0 TX/RX (ROM bootloader chatter): left free.
//   - GPIO15..18 sit together on one side of most S3 devkits: short, tidy
//     runs for the two UARTs; none of them are strapping or PSRAM pins.
//     (15/16 double as the optional 32 kHz crystal pads, unused here.)

#define PIN_FC_RX         7   // <- Pixhawk TELEM2 pin 2 (FC TX out)
#define PIN_FC_TX         6   // -> Pixhawk TELEM2 pin 3 (FC RX in)
#define PIN_MODEM_RX     15   // <- SIM7600 TXD (TX/RX swapped on this build's wiring)
#define PIN_MODEM_TX     16   // -> SIM7600 RXD
#define PIN_MODEM_DTR    -1   // SIM7600 DTR not wired -> "+++" escape fallback
#define PIN_MODEM_PWRKEY -1   // SIM7600 PWRKEY not wired -> no hard-cycle rung
#define PIN_STATUS_LED   48   // onboard WS2812 RGB on most S3 devkits
                              // (core defines RGB_BUILTIN=48 -> color codes)

// ----- Ra-02 (SX1278) LoRa backup radio, SPI ------------------------------
#define PIN_LORA_SCK     13
#define PIN_LORA_MISO    11
#define PIN_LORA_MOSI    12
#define PIN_LORA_NSS     10
#define PIN_LORA_DIO0     5   // polled, not interrupt-driven (may be -1)
#define PIN_LORA_RST      4

#else

// ----- classic ESP32 (WROOM devkit) ----------------------------------------
// Pin selection rationale for the classic ESP32:
//   - GPIO16/17 are the traditional UART2 pins on WROOM devkits; both are
//     free of strapping duties. (CAUTION: on WROVER modules 16/17 are taken
//     by PSRAM -- use a WROOM board for this pin map.)
//   - GPIO25/26/27/33 are plain, boot-safe GPIOs with no strapping role and
//     no flash/PSRAM conflict; grouped on one header side for clean wiring.
//   - GPIO6..11 (SPI flash) and input-only GPIO34..39 avoided for outputs.
//   - Strapping pins GPIO0/2/5/12/15 avoided for wiring; GPIO2 is used only
//     for the onboard LED (output after boot -- the devkit already ships
//     with the LED there, so it cannot interfere with strapping).

#define PIN_FC_RX        16   // <- Pixhawk TELEM2 pin 2 (FC TX out)
#define PIN_FC_TX        17   // -> Pixhawk TELEM2 pin 3 (FC RX in)
#define PIN_MODEM_RX     26   // <- SIM7600 TXD
#define PIN_MODEM_TX     27   // -> SIM7600 RXD
#define PIN_MODEM_DTR    25   // -> SIM7600 DTR (optional; -1 if unwired)
#define PIN_MODEM_PWRKEY 33   // -> SIM7600 PWRKEY (optional; -1 if unwired)
#define PIN_STATUS_LED    2   // onboard blue LED on most classic devkits

// ----- Ra-02 (SX1278) LoRa backup radio, SPI (VSPI-adjacent pins) ---------
#define PIN_LORA_SCK     18
#define PIN_LORA_MISO    19
#define PIN_LORA_MOSI    23
#define PIN_LORA_NSS      4
#define PIN_LORA_DIO0    32   // polled, not interrupt-driven (may be -1)
#define PIN_LORA_RST     14

#endif  // CONFIG_IDF_TARGET_ESP32S3

// ---------------------------------------------------------------------------
// LoRa backup link (Ra-02 = SX1278, 433 MHz band)
// Air side and ground receiver MUST match on every value in this block.
// SF9/125k trades ~1.7 kbit/s raw for solid range; the tee below is rate-
// limited so the backup stream fits the airtime budget with margin. Set
// LORA_SF to 7 for high-rate bench tests, back to 9 (or higher) for range.
// ---------------------------------------------------------------------------
#define LORA_FREQ_HZ     433000000UL
#define LORA_SF          9       // spreading factor 6..12
#define LORA_BW_HZ       125000  // 125 kHz, the Ra-02 sweet spot
#define LORA_CR_DENOM    5       // coding rate 4/5
#define LORA_SYNC_WORD   0x12    // private network (0x34 = LoRaWAN, avoid)
#define LORA_TX_DBM      17      // PA_BOOST output; Ra-02 max is 20
#define LORA_PREAMBLE    8

// MAVLink tee -> LoRa bundling. Selected downlink messages are copied into a
// bundle buffer and sent as ONE LoRa packet every LORA_BUNDLE_MS (or earlier
// if LORA_BUNDLE_FLUSH bytes accumulate). The 2 s cadence is dictated by the
// ground station: GCS link-lost logic wants a HEARTBEAT at least every 5 s,
// and a typical HB-only packet (17 B) at SF9 is ~90 ms airtime -> ~5% duty.
#define LORA_BUNDLE_MS      2000
#define LORA_BUNDLE_MAX      200  // hard cap per LoRa packet (SX1278 max 255)
#define LORA_BUNDLE_FLUSH    120  // pending bytes that trigger an early send
#define LORA_BEACON_MS      5000  // ASCII status beacon cadence when the FC
#define LORA_FC_QUIET_MS   10000  // ...has been silent this long (bench mode)

// ---------------------------------------------------------------------------
// Serial link parameters
// ---------------------------------------------------------------------------
#define FC_BAUD          115200  // default; boot-time auto-baud scan overrides
#define MODEM_BAUD       115200  // SIM7600 AT/data port (transparent CONNECT
                                 // reports "CONNECT 115200" at this rate)

// ---------------------------------------------------------------------------
// Buffering and pacing
// ---------------------------------------------------------------------------
#define FC_RING_SIZE       8192  // bytes; FC->modem staging ring. Sized to
                                 // hold several seconds of telemetry while
                                 // the modem reconnects (overflow policy:
                                 // drop oldest 25%, keep freshest frames).
#define UART_RX_BUF        8192  // bytes; hardware RX buffer for BOTH UARTs.
                                 // Must be set via setRxBufferSize() BEFORE
                                 // Serial.begin() or it silently stays 256.
#define FLUSH_INTERVAL_MS    20  // max ms telemetry sits in the ring before
                                 // being pushed to the modem (uplink pacing
                                 // works around undocumented modem coalescing)
#define FLUSH_THRESHOLD    1024  // bytes pending that trigger an early flush
#define MAX_WRITE_CHUNK    1460  // bytes per modem write; one TCP MSS so the
                                 // modem never has to fragment a burst

// ---------------------------------------------------------------------------
// Link supervision
// ---------------------------------------------------------------------------
#define LINK_DEAD_MS       8000  // no modem->FC bytes for this long -> link
                                 // suspect. The relay sends a 1 Hz keepalive
                                 // HEARTBEAT toward the drone, so a healthy
                                 // link is never silent for 8 s.
#define WDT_TIMEOUT_S        15  // esp_task_wdt timeout; loop() resets it
                                 // every pass, so only a true lockup trips it

// ---------------------------------------------------------------------------
// Factory defaults (overridable at runtime via USB CLI + Preferences "save")
// ---------------------------------------------------------------------------
#define DEFAULT_SERVER_HOST  "192.168.1.100"  // relay PC (LAN bench default;
                                              // set your public IP / DDNS /
                                              // VPS host via CLI, no reflash)
#define DEFAULT_SERVER_PORT  5701             // relay drone dial-in port
#define DEFAULT_APN          "web"            // carrier APN (NTC = "web")
#define DEFAULT_TOKEN        "hexa4g"         // auth line sent after connect:
                                              // "HEXA4G-KEY <token>\n"

#endif  // HEXA4G_CONFIG_H
