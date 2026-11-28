// lora_sx1278.cpp -- see lora_sx1278.h. ASCII only.

#include "lora_sx1278.h"
#include <SPI.h>

// ---- SX1276/77/78 register map (LoRa page) --------------------------------
static const uint8_t R_FIFO            = 0x00;
static const uint8_t R_OP_MODE         = 0x01;
static const uint8_t R_FRF_MSB         = 0x06;
static const uint8_t R_FRF_MID         = 0x07;
static const uint8_t R_FRF_LSB         = 0x08;
static const uint8_t R_PA_CONFIG       = 0x09;
static const uint8_t R_OCP             = 0x0B;
static const uint8_t R_LNA             = 0x0C;
static const uint8_t R_FIFO_ADDR_PTR   = 0x0D;
static const uint8_t R_FIFO_TX_BASE    = 0x0E;
static const uint8_t R_FIFO_RX_BASE    = 0x0F;
static const uint8_t R_FIFO_RX_CURRENT = 0x10;
static const uint8_t R_IRQ_FLAGS       = 0x12;
static const uint8_t R_RX_NB_BYTES     = 0x13;
static const uint8_t R_PKT_SNR         = 0x19;
static const uint8_t R_PKT_RSSI        = 0x1A;
static const uint8_t R_MODEM_CONFIG1   = 0x1D;
static const uint8_t R_MODEM_CONFIG2   = 0x1E;
static const uint8_t R_PREAMBLE_MSB    = 0x20;
static const uint8_t R_PREAMBLE_LSB    = 0x21;
static const uint8_t R_PAYLOAD_LENGTH  = 0x22;
static const uint8_t R_MODEM_CONFIG3   = 0x26;
static const uint8_t R_DETECT_OPT      = 0x31;
static const uint8_t R_DETECT_THRESH   = 0x37;
static const uint8_t R_SYNC_WORD       = 0x39;
static const uint8_t R_PA_DAC          = 0x4D;
static const uint8_t R_VERSION         = 0x42;

// R_OP_MODE bits
static const uint8_t LONG_RANGE  = 0x80;   // LoRa page select (write in SLEEP)
static const uint8_t MODE_SLEEP  = 0x00;
static const uint8_t MODE_STDBY  = 0x01;
static const uint8_t MODE_TX     = 0x03;
static const uint8_t MODE_RXCONT = 0x05;

// R_IRQ_FLAGS bits
static const uint8_t IRQ_RX_DONE  = 0x40;
static const uint8_t IRQ_CRC_ERR  = 0x20;
static const uint8_t IRQ_TX_DONE  = 0x08;

// A 200 B packet at SF12/125k is ~6 s airtime; anything past 10 s means the
// TX_DONE flag was lost (glitch/brownout) -- force the radio back to RX.
static const uint32_t TX_STUCK_MS = 10000;

static const SPISettings kSpi(8000000, MSBFIRST, SPI_MODE0);  // chip max is 10 MHz

uint8_t LoraSX1278::rdReg(uint8_t addr) {
  SPI.beginTransaction(kSpi);
  digitalWrite(_nss, LOW);
  SPI.transfer(addr & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(_nss, HIGH);
  SPI.endTransaction();
  return v;
}

void LoraSX1278::wrReg(uint8_t addr, uint8_t val) {
  SPI.beginTransaction(kSpi);
  digitalWrite(_nss, LOW);
  SPI.transfer(addr | 0x80);
  SPI.transfer(val);
  digitalWrite(_nss, HIGH);
  SPI.endTransaction();
}

void LoraSX1278::setMode(uint8_t mode) {
  wrReg(R_OP_MODE, LONG_RANGE | mode);
}

void LoraSX1278::enterRx() {
  wrReg(R_FIFO_ADDR_PTR, 0x00);
  setMode(MODE_RXCONT);
}

bool LoraSX1278::begin(const LoraSettings& s) {
  _nss = s.nss;
  _rst = s.rst;
  _dio0 = s.dio0;

  pinMode(_nss, OUTPUT);
  digitalWrite(_nss, HIGH);
  if (_dio0 >= 0) pinMode(_dio0, INPUT);

  SPI.begin(s.sck, s.miso, s.mosi, s.nss);

  // Hard reset: RST low >100 us, then >5 ms to wake (datasheet 7.2.2).
  pinMode(_rst, OUTPUT);
  digitalWrite(_rst, LOW);
  delay(2);
  digitalWrite(_rst, HIGH);
  delay(10);

  _version = rdReg(R_VERSION);
  if (_version != 0x12) {          // SX1276/77/78 all read 0x12
    _detected = false;
    return false;
  }
  _detected = true;

  // LoRa page is only selectable from SLEEP.
  wrReg(R_OP_MODE, MODE_SLEEP);
  delay(2);
  wrReg(R_OP_MODE, LONG_RANGE | MODE_SLEEP);
  delay(2);

  // Carrier: FRF = freq / (Fxosc / 2^19), Fxosc = 32 MHz -> step 61.035 Hz.
  uint64_t frf = ((uint64_t)s.freqHz << 19) / 32000000UL;
  wrReg(R_FRF_MSB, (uint8_t)(frf >> 16));
  wrReg(R_FRF_MID, (uint8_t)(frf >> 8));
  wrReg(R_FRF_LSB, (uint8_t)(frf >> 0));

  // PA_BOOST (the Ra-02 antenna port is wired to PA_BOOST, not RFO).
  int8_t dbm = s.txDbm;
  if (dbm < 2)  dbm = 2;
  if (dbm > 20) dbm = 20;
  if (dbm > 17) {
    wrReg(R_PA_DAC, 0x87);                       // +20 dBm high-power mode
    wrReg(R_PA_CONFIG, 0x80 | (uint8_t)(dbm - 5));
  } else {
    wrReg(R_PA_DAC, 0x84);                       // normal mode
    wrReg(R_PA_CONFIG, 0x80 | (uint8_t)(dbm - 2));
  }
  wrReg(R_OCP, 0x20 | 0x0F);                     // over-current trim: 120 mA
  wrReg(R_LNA, rdReg(R_LNA) | 0x03);             // LNA boost (HF port)

  // Modem config 1: BW | CR | explicit header.
  uint8_t bwBits;
  if      (s.bwHz <= 7800)   bwBits = 0;
  else if (s.bwHz <= 10400)  bwBits = 1;
  else if (s.bwHz <= 15600)  bwBits = 2;
  else if (s.bwHz <= 20800)  bwBits = 3;
  else if (s.bwHz <= 31250)  bwBits = 4;
  else if (s.bwHz <= 41700)  bwBits = 5;
  else if (s.bwHz <= 62500)  bwBits = 6;
  else if (s.bwHz <= 125000) bwBits = 7;
  else if (s.bwHz <= 250000) bwBits = 8;
  else                       bwBits = 9;
  uint8_t cr = s.crDenom;
  if (cr < 5) cr = 5;
  if (cr > 8) cr = 8;
  wrReg(R_MODEM_CONFIG1, (uint8_t)((bwBits << 4) | ((cr - 4) << 1)));

  // Modem config 2: SF | RX CRC on.
  uint8_t sf = s.sf;
  if (sf < 6)  sf = 6;
  if (sf > 12) sf = 12;
  wrReg(R_MODEM_CONFIG2, (uint8_t)((sf << 4) | 0x04));

  // SF6 needs implicit-header + special detection values per datasheet; this
  // driver only supports explicit header, so treat SF6 requests as SF7 would
  // behave -- but still program the recommended detection registers.
  wrReg(R_DETECT_OPT,    (sf == 6) ? 0xC5 : 0xC3);
  wrReg(R_DETECT_THRESH, (sf == 6) ? 0x0C : 0x0A);

  // Low-data-rate optimize is MANDATORY when symbol time > 16 ms
  // (SF11/SF12 at 125 kHz). AGC auto on.
  uint32_t symUs = ((uint32_t)1 << sf) * 1000000UL / s.bwHz;
  wrReg(R_MODEM_CONFIG3, (symUs > 16000 ? 0x08 : 0x00) | 0x04);

  wrReg(R_PREAMBLE_MSB, (uint8_t)(s.preamble >> 8));
  wrReg(R_PREAMBLE_LSB, (uint8_t)(s.preamble & 0xFF));
  wrReg(R_SYNC_WORD, s.syncWord);

  // Whole 256 B FIFO for whichever direction is active.
  wrReg(R_FIFO_TX_BASE, 0x00);
  wrReg(R_FIFO_RX_BASE, 0x00);

  wrReg(R_IRQ_FLAGS, 0xFF);                      // clear everything
  setMode(MODE_STDBY);
  delay(2);
  enterRx();
  return true;
}

bool LoraSX1278::send(const uint8_t* data, size_t n) {
  if (!_detected || _txBusy || n == 0 || n > MAX_PKT) return false;

  setMode(MODE_STDBY);
  wrReg(R_FIFO_ADDR_PTR, 0x00);
  SPI.beginTransaction(kSpi);
  digitalWrite(_nss, LOW);
  SPI.transfer(R_FIFO | 0x80);
  for (size_t i = 0; i < n; i++) SPI.transfer(data[i]);
  digitalWrite(_nss, HIGH);
  SPI.endTransaction();
  wrReg(R_PAYLOAD_LENGTH, (uint8_t)n);
  wrReg(R_IRQ_FLAGS, IRQ_TX_DONE);
  setMode(MODE_TX);

  _txBusy = true;
  _txStartMs = millis();
  return true;
}

void LoraSX1278::service() {
  if (!_detected) return;

  uint8_t irq = rdReg(R_IRQ_FLAGS);

  if (_txBusy) {
    if (irq & IRQ_TX_DONE) {
      wrReg(R_IRQ_FLAGS, IRQ_TX_DONE);
      _txBusy = false;
      _txCount++;
      enterRx();
    } else if (millis() - _txStartMs > TX_STUCK_MS) {
      _txBusy = false;                           // lost flag -- recover
      wrReg(R_IRQ_FLAGS, 0xFF);
      setMode(MODE_STDBY);
      enterRx();
    }
    return;                                      // TX owns the radio
  }

  if (irq & IRQ_RX_DONE) {
    if (irq & IRQ_CRC_ERR) {
      _crcErrors++;
      wrReg(R_IRQ_FLAGS, IRQ_RX_DONE | IRQ_CRC_ERR);
    } else {
      uint8_t n = rdReg(R_RX_NB_BYTES);
      wrReg(R_FIFO_ADDR_PTR, rdReg(R_FIFO_RX_CURRENT));
      SPI.beginTransaction(kSpi);
      digitalWrite(_nss, LOW);
      SPI.transfer(R_FIFO & 0x7F);
      for (uint8_t i = 0; i < n; i++) _rxBuf[i] = SPI.transfer(0x00);
      digitalWrite(_nss, HIGH);
      SPI.endTransaction();
      _rxLen = n;                                // overwrite any unread packet
      _rxCount++;

      // Packet RSSI (dBm, HF port): -157 + reg, corrected by SNR when < 0.
      int8_t snrRaw = (int8_t)rdReg(R_PKT_SNR);
      _lastSnr = snrRaw * 0.25f;
      int rssi = -157 + (int)rdReg(R_PKT_RSSI);
      if (_lastSnr < 0) rssi += (int)_lastSnr;
      _lastRssi = rssi;

      wrReg(R_IRQ_FLAGS, IRQ_RX_DONE);
    }
  }
}

size_t LoraSX1278::receive(uint8_t* buf, size_t maxn, int* rssi, float* snr) {
  if (_rxLen == 0) return 0;
  size_t n = (_rxLen < maxn) ? _rxLen : maxn;
  memcpy(buf, _rxBuf, n);
  if (rssi) *rssi = _lastRssi;
  if (snr)  *snr  = _lastSnr;
  _rxLen = 0;
  return n;
}
