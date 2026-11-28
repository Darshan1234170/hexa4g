// lora_sx1278.h -- minimal SX1278 (AI-Thinker Ra-02) LoRa driver for HEXA4G.
//
// Self-contained register-level driver, no external library. Designed to the
// same contract style as sim7600.h: a non-blocking service() called from
// loop(), polled IRQ flags (no interrupts -- DIO0 is optional and unused),
// single outstanding TX, RX-continuous whenever not transmitting.
//
// All pins and radio parameters are passed to begin(), so this file has no
// dependency on config.h and is shared verbatim by the air-side bridge and
// the ground receiver sketch. Keep the two copies identical.
//
// ASCII only in this file per project rules.

#ifndef HEXA4G_LORA_SX1278_H
#define HEXA4G_LORA_SX1278_H

#include <Arduino.h>

struct LoraSettings {
  int      sck, miso, mosi, nss;  // SPI pins (driver calls SPI.begin with these)
  int      dio0;                  // optional, -1 if unwired (driver polls regs)
  int      rst;                   // reset pin, required
  uint32_t freqHz;                // e.g. 433000000
  uint8_t  sf;                    // spreading factor 6..12
  uint32_t bwHz;                  // 7800..500000; 125000 typical
  uint8_t  crDenom;               // coding rate 4/x, x = 5..8
  uint8_t  syncWord;              // 0x12 private
  int8_t   txDbm;                 // 2..20 (PA_BOOST; 18..20 engages high-power DAC)
  uint16_t preamble;              // symbols, 8 typical
};

class LoraSX1278 {
public:
  static const size_t MAX_PKT = 255;

  // Resets the chip, verifies REG_VERSION (0x12), applies the settings and
  // enters RX-continuous. Returns false (and detected()==false) if the chip
  // does not respond -- all other methods then become safe no-ops.
  bool begin(const LoraSettings& s);

  // Poll IRQ flags: completes TX (returns to RX), captures received packets.
  // Call every loop() pass. Never blocks.
  void service();

  bool    detected() const { return _detected; }
  uint8_t version()  const { return _version; }

  // Queue one packet for transmission. Returns false if not detected, a TX
  // is already in flight, or n is 0/oversize. Non-blocking: completion is
  // observed by service(); txBusy() goes false when done.
  bool send(const uint8_t* data, size_t n);
  bool txBusy() const { return _txBusy; }

  // Fetch the last received packet (once). Returns payload length, 0 if none
  // pending. rssi/snr may be NULL.
  size_t receive(uint8_t* buf, size_t maxn, int* rssi = NULL, float* snr = NULL);

  uint32_t txCount()  const { return _txCount; }
  uint32_t rxCount()  const { return _rxCount; }
  uint32_t crcErrors() const { return _crcErrors; }
  int      lastRssi() const { return _lastRssi; }   // dBm, 0 until first RX
  float    lastSnr()  const { return _lastSnr; }

private:
  uint8_t rdReg(uint8_t addr);
  void    wrReg(uint8_t addr, uint8_t val);
  void    setMode(uint8_t mode);      // OR'd with LONG_RANGE bit
  void    enterRx();

  bool     _detected  = false;
  uint8_t  _version   = 0;
  int      _nss = -1, _rst = -1, _dio0 = -1;
  bool     _txBusy    = false;
  uint32_t _txStartMs = 0;
  uint32_t _txCount   = 0;
  uint32_t _rxCount   = 0;
  uint32_t _crcErrors = 0;
  int      _lastRssi  = 0;
  float    _lastSnr   = 0;

  uint8_t  _rxBuf[MAX_PKT];
  size_t   _rxLen     = 0;   // >0 = one packet pending for receive()
};

#endif // HEXA4G_LORA_SX1278_H
