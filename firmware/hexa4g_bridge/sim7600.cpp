// sim7600.cpp -- SIM7600G-H driver implementation for the HEXA4G bridge (B2).
//
// Design notes (why it looks like this):
//   * Everything is a non-blocking step machine driven by service().  Even in
//     "allowed to block ~100 ms" states we never actually sleep: each call
//     drains available UART bytes, checks tokens/deadlines and returns, so a
//     single call is cheap and the WDT in the sketch is always fed.
//   * AT responses accumulate in _resp and are matched with a binary-safe
//     memfind (NOT strstr): right after "CONNECT" the stream turns into raw
//     binary data, and a stray 0x00 must not blind the matcher.  Bytes that
//     arrive glued to the CONNECT/ATO banner are preserved in _carry and
//     handed to readData() -- nothing from the data path is ever dropped.
//   * In M_CONNECTED, service() does timer/flag checks only (<2 ms).  All
//     connected-mode UART IO happens in readData()/writeData() which the
//     sketch calls every loop.  readData() feeds the rolling
//     "\r\nCLOSED\r\n" scanner (trigger only -- the bytes still go to the
//     FC verbatim) and refreshes the inbound-idle timer.
//   * Suspicion flow: no inbound for LINK_DEAD_MS -> escape data mode (DTR
//     pulse if wired and AT&D1 set, else "+++" with >=1.1 s guards) ->
//     AT+CIPOPEN? -> socket still open: ATO resume (false alarm, TCP intact,
//     token NOT resent) / closed or silent: reconnect ladder.
//   * Reconnect ladder (attempt n, backoff min(1000*2^n,30000)+0..500 ms):
//       1-3  : CIPCLOSE=0, CIPOPEN again
//       4-6  : CIPCLOSE + NETCLOSE, then rebuild via PDP_CONFIG -> NETOPEN
//              (re-asserting CIPMODE=1 costs nothing and guards against a
//              modem that lost it -- superset of the spec's rebuild)
//       7-9  : AT+CFUN=1,1 soft reset, re-init from WAIT_BOOT
//       10+  : PWRKEY hard cycle (if wired), counter reset to 0
//     The counter only resets after a successful connect WITH subsequent
//     inbound traffic (a connect that instantly goes silent keeps climbing).
//   * PWRKEY cycle: 3 s LOW = power-off for a running modem, then a separate
//     500 ms LOW pulse = power-on.  A single 3 s pulse alone would leave a
//     running modem OFF; the extra short pulse is ignored by a modem that was
//     already booting (power-off needs >=2.5 s).  Assumes direct active-low
//     wiring of the breakout PWRKEY pin.
//
// ASCII only in this file per project rules.

#include "sim7600.h"

#include <string.h>
#include <stdlib.h>
#include "esp_random.h"

// ---------------------------------------------------------------- constants

// Exact remote-close marker the modem inserts into the RX stream when the
// peer closes the socket in transparent mode.
static const char CLOSED_PAT[] = "\r\nCLOSED\r\n";
static const uint8_t CLOSED_PAT_LEN = 10;

static const char* const STATE_NAMES[] = {
  "POWERUP", "WAIT_BOOT", "CHECK_SIM", "WAIT_NET", "PDP_CONFIG",
  "NETOPEN", "CONNECTING", "CONNECTED", "BACKOFF", "HARD_RESET"
};

// Binary-safe substring search (strstr would stop at NUL bytes, which can
// legally appear once the stream carries MAVLink).
static const char* memfind(const uint8_t* hay, size_t hayLen, const char* needle) {
  size_t nl = strlen(needle);
  if (nl == 0 || hayLen < nl) return NULL;
  for (size_t i = 0; i + nl <= hayLen; i++) {
    if (hay[i] == (uint8_t)needle[0] && memcmp(hay + i, needle, nl) == 0) {
      return (const char*)(hay + i);
    }
  }
  return NULL;
}

// ---------------------------------------------------------------- public API

void Sim7600::begin(HardwareSerial* ser, const ModemConfig& cfg, int dtrPin, int pwrkeyPin) {
  _ser = ser;
  _cfg = cfg;
  _dtr = dtrPin;
  _pwrkey = pwrkeyPin;

  if (_dtr >= 0) {
    pinMode(_dtr, OUTPUT);
    digitalWrite(_dtr, LOW);      // DTR asserted (ON) = allowed to stay in data mode
  }
  if (_pwrkey >= 0) {
    pinMode(_pwrkey, OUTPUT);
    digitalWrite(_pwrkey, HIGH);  // inactive (PWRKEY is active LOW)
  }

  _rssi = -1;
  _connected = false;
  _verifying = false;
  _escWhy = ESC_NONE;
  _forceDead = false;
  _attempt = 0;
  _connectCount = 0;
  _awaitInbound = false;
  _closedPos = 0;
  _closedSeen = false;
  _respLen = 0;
  _resp[0] = 0;
  _carryLen = 0;
  _carryPos = 0;
  _lastInboundMs = millis();
  _lastTxMs = 0;

  enterState(M_POWERUP);
}

void Sim7600::service() {
  if (_ser == NULL) return;

  // Strict fast path: connected-mode supervision is timers and flags only.
  if (_state == M_CONNECTED && !_verifying) {
    svcConnected();
    return;
  }

  if (waiting()) return;   // a snooze() timed wait is in progress

  if (_verifying) {        // suspected-dead link probe (reported as CONNECTING)
    svcVerify();
    return;
  }

  switch (_state) {
    case M_POWERUP:    svcPowerup();    break;
    case M_WAIT_BOOT:  svcWaitBoot();   break;
    case M_CHECK_SIM:  svcCheckSim();   break;
    case M_WAIT_NET:   svcWaitNet();    break;
    case M_PDP_CONFIG: svcPdpConfig();  break;
    case M_NETOPEN:    svcNetopen();    break;
    case M_CONNECTING: svcConnecting(); break;
    case M_BACKOFF:    svcBackoff();    break;
    case M_HARD_RESET: svcHardReset();  break;
    default: break;
  }
}

bool Sim7600::connected() const {
  return _connected;
}

ModemState Sim7600::state() const {
  return _state;
}

const char* Sim7600::stateName() const {
  return STATE_NAMES[_state];
}

int Sim7600::rssi() const {
  return _rssi;
}

size_t Sim7600::writeData(const uint8_t* b, size_t n) {
  if (!_connected || b == NULL || n == 0) return 0;
  int room = _ser->availableForWrite();
  if (room <= 0) return 0;                       // never block on a full TX buffer
  size_t w = ((size_t)room < n) ? (size_t)room : n;
  w = _ser->write(b, w);
  if (w > 0) _lastTxMs = millis();               // "+++" guard reference
  return w;
}

size_t Sim7600::readData(uint8_t* b, size_t maxn) {
  if (!_connected || b == NULL || maxn == 0) return 0;
  size_t n = 0;

  // Bytes that arrived glued to the CONNECT/ATO banner come out first.
  while (_carryPos < _carryLen && n < maxn) {
    b[n++] = _carry[_carryPos++];
  }
  if (_carryPos >= _carryLen) { _carryPos = 0; _carryLen = 0; }

  while (n < maxn && _ser->available() > 0) {
    int c = _ser->read();
    if (c < 0) break;
    b[n++] = (uint8_t)c;
  }

  if (n > 0) {
    _lastInboundMs = millis();
    if (_awaitInbound) {
      // Connect is only proven good once the relay talks back; only now does
      // the reconnect ladder counter reset.
      _awaitInbound = false;
      _attempt = 0;
    }
    // Trigger-only scan: the bytes themselves are returned verbatim to the FC
    // (binary MAVLink may legally contain any pattern; a false positive is
    // resolved by the CIPOPEN? verify, a true CLOSED means we are already
    // back in command mode).
    for (size_t i = 0; i < n; i++) feedClosed(b[i]);
  }
  return n;
}

void Sim7600::noteLinkDead() {
  // Consumed by svcConnected() on the next service() pass.  Outside the
  // connected state the machine is already reconnecting -- nothing to force.
  if (_connected) _forceDead = true;
}

uint32_t Sim7600::reconnectCount() const {
  return (_connectCount > 0) ? (_connectCount - 1) : 0;
}

// ------------------------------------------------------------ small helpers

void Sim7600::enterState(ModemState s) {
  _state = s;
  _step = 0;
  _tryCount = 0;
  if (s == M_WAIT_BOOT) {
    clearResp();
    armDeadline(30000);          // overall boot-URC / AT-poll window
    _lastAtPollMs = 0;
  } else if (s == M_WAIT_NET) {
    _csqTries = 0;
    _regStartMs = 0;
    _regUseCereg = true;
  }
}

void Sim7600::snooze(uint32_t ms, uint8_t nextStep) {
  _waitUntil = millis() + ms;
  _stepAfterWait = nextStep;
  _step = STEP_WAIT;
}

bool Sim7600::waiting() {
  if (_step != STEP_WAIT) return false;
  if ((int32_t)(millis() - _waitUntil) < 0) return true;
  _step = _stepAfterWait;
  return false;
}

void Sim7600::sendCmd(const char* cmd) {
  _ser->print(cmd);
  _ser->print("\r");
}

void Sim7600::pumpResp() {
  // Bounded drain so one service() call stays cheap even with an 8 KB RX
  // buffer behind it.
  int guard = 512;
  while (guard-- > 0 && _ser->available() > 0) {
    int c = _ser->read();
    if (c < 0) break;
    if (_respLen >= RESP_BUF) {
      // Keep the tail: expected tokens always live near the end.
      memmove(_resp, _resp + (_respLen - RESP_KEEP), RESP_KEEP);
      _respLen = RESP_KEEP;
    }
    _resp[_respLen++] = (uint8_t)c;
    _resp[_respLen] = 0;         // sentinel for atoi()
  }
}

void Sim7600::clearResp() {
  _respLen = 0;
  _resp[0] = 0;
}

const char* Sim7600::respFind(const char* tok) const {
  return memfind(_resp, _respLen, tok);
}

bool Sim7600::respHas(const char* tok) const {
  return respFind(tok) != NULL;
}

void Sim7600::armDeadline(uint32_t ms) {
  _deadline = millis() + ms;
}

bool Sim7600::expired() const {
  return (int32_t)(millis() - _deadline) >= 0;
}

bool Sim7600::parseCsq() {
  const char* p = respFind("+CSQ:");
  if (!p) return false;
  // Require the line terminator so a split "+CSQ: 1" / "7,99" burst cannot be
  // parsed as rssi=1.
  size_t i = (size_t)((const uint8_t*)p - _resp);
  while (i < _respLen && _resp[i] != '\r' && _resp[i] != '\n') i++;
  if (i >= _respLen) return false;
  int v = atoi(p + 5);
  _rssi = (v >= 0 && v <= 31) ? v : -1;   // 99 = unknown
  return true;
}

bool Sim7600::regOk(const char* prefix) const {
  // Accept "+C(E)REG: <n>,1" or ",5" (registered home / roaming).
  const char* p = respFind(prefix);
  if (!p) return false;
  const uint8_t* q = (const uint8_t*)p;
  const uint8_t* end = _resp + _respLen;
  while (q < end && *q != ',' && *q != '\r' && *q != '\n') q++;
  if (q >= end || *q != ',') return false;
  q++;
  if (q >= end) return false;
  uint8_t s = *q;
  uint8_t after = (q + 1 < end) ? q[1] : 0;
  return (s == '1' || s == '5') && !(after >= '0' && after <= '9');
}

void Sim7600::feedClosed(uint8_t c) {
  if (c == (uint8_t)CLOSED_PAT[_closedPos]) {
    _closedPos++;
    if (_closedPos >= CLOSED_PAT_LEN) {
      _closedSeen = true;
      _closedPos = 0;
    }
  } else {
    // Restart; the current byte may itself begin a new match ("\r").
    _closedPos = (c == (uint8_t)CLOSED_PAT[0]) ? 1 : 0;
  }
}

void Sim7600::sendTokenLine() {
  // One ASCII auth line BEFORE any MAVLink bytes -- relay contract.
  _ser->print("HEXA4G-KEY ");
  _ser->print(_cfg.token);
  _ser->print("\n");
  _lastTxMs = millis();
}

void Sim7600::onConnectEstablished(bool resumed) {
  _connected = true;
  _verifying = false;
  _escWhy = ESC_NONE;
  _forceDead = false;
  _closedPos = 0;
  _closedSeen = false;
  _lastInboundMs = millis();
  if (!resumed) {
    // ATO resume is the same TCP connection: token is NOT resent and it does
    // not count as a new connect.
    _connectCount++;
    _awaitInbound = true;
  }
  enterState(M_CONNECTED);
}

void Sim7600::declareDead() {
  _connected = false;
  _verifying = false;
  _escWhy = ESC_NONE;
  _carryLen = 0;
  _carryPos = 0;
  _attempt++;
  beginBackoff();
}

void Sim7600::escalateRadio() {
  // Init-phase hard failure (registration stuck, PDP refused, NETOPEN loop):
  // jump the ladder straight to the CFUN=1,1 tier -- a radio reset is the
  // right medicine, retrying CIPOPEN is not.
  _connected = false;
  _verifying = false;
  _carryLen = 0;
  _carryPos = 0;
  if (_attempt < 7) _attempt = 7; else _attempt++;
  beginBackoff();
}

void Sim7600::beginBackoff() {
  uint32_t n = _attempt;
  uint32_t base = (n >= 5) ? 30000UL : (1000UL << n);   // min(1000*2^n, 30000)
  if (base > 30000UL) base = 30000UL;
  _backoffUntil = millis() + base + (esp_random() % 501UL);
  enterState(M_BACKOFF);
}

int Sim7600::checkConnectLine() {
  // Returns 0 = keep waiting, 1 = CONNECT (transparent pipe up), -1 = failed.
  // Success in transparent mode is the "CONNECT [rate]" banner, NOT +CIPOPEN.
  // "CONNECT FAIL" shares the prefix, so the verdict waits for a complete
  // line.  Anything after the banner terminator is already data-mode payload
  // and is stashed into _carry for readData().
  const char* p = respFind("CONNECT");
  if (!p) {
    if (respHas("ERROR") || respHas("NO CARRIER")) return -1;
    const char* q = respFind("+CIPOPEN: 0,");
    if (q) {
      int err = atoi(q + 12);
      if (err != 0) return -1;   // command-mode style failure report
    }
    return 0;
  }
  size_t start = (size_t)((const uint8_t*)p - _resp);
  size_t i = start;
  while (i < _respLen && _resp[i] != '\r' && _resp[i] != '\n') i++;
  if (i >= _respLen) return 0;   // banner line not complete yet
  for (size_t k = start; k + 4 <= i; k++) {
    if (memcmp(_resp + k, "FAIL", 4) == 0) return -1;   // CONNECT FAIL
  }
  // Skip the banner terminator (CR then optional LF), keep the rest.
  if (i < _respLen && _resp[i] == '\r') i++;
  if (i < _respLen && _resp[i] == '\n') i++;
  size_t n = _respLen - i;
  if (n > CARRY_BUF) n = CARRY_BUF;
  if (n > 0) memcpy(_carry, _resp + i, n);
  _carryLen = n;
  _carryPos = 0;
  return 1;
}

// -------------------------------------------------------- state handlers

void Sim7600::svcPowerup() {
  if (_step == 0) {
    snooze(100, 1);              // let a just-powered modem settle
    return;
  }
  enterState(M_WAIT_BOOT);
}

void Sim7600::svcWaitBoot() {
  pumpResp();
  switch (_step) {
    case 0:
      // Any boot URC, or an OK from the AT poll, proves the modem is alive.
      if (respHas("PB DONE") || respHas("SMS DONE") || respHas("+CPIN: READY") ||
          respHas("RDY") || respHas("OK")) {
        clearResp();
        snooze(300, 1);          // brief settle before the init burst
        return;
      }
      {
        uint32_t now = millis();
        if ((uint32_t)(now - _lastAtPollMs) >= 1000UL) {
          _lastAtPollMs = now;
          sendCmd("AT");         // fallback poll (URCs may have been missed)
          // A modem that survived an MCU-only reboot may still sit in
          // TRANSPARENT DATA MODE from the previous session -- it forwards
          // our AT polls into the old TCP pipe and never answers. Without
          // DTR/PWRKEY wires the only way out is the "+++" guard-time
          // escape, so try one every few silent polls (harmless when the
          // modem is genuinely still booting).
          if (++_tryCount >= 5) {
            _tryCount = 0;
            snooze(1200, 2);     // >=1 s of TX silence before the escape
            return;
          }
        }
      }
      if (expired()) {           // 30 s with no sign of life
        if (_pwrkey >= 0) {
          enterState(M_HARD_RESET);
        } else {
          clearResp();
          armDeadline(30000);    // nothing else we can do: keep polling
        }
      }
      return;

    case 1:
      enterState(M_CHECK_SIM);   // settle finished, modem is alive
      return;

    // ---- stale-data-mode escape: +++ then tear down the old session ----
    case 2:
      _ser->print("+++");        // raw, no CR; needs >=1 s silence both sides
      snooze(1200, 3);
      return;
    case 3:
      clearResp();
      sendCmd("AT+CIPCLOSE=0");  // close the zombie TCP link (may just ERROR)
      snooze(600, 4);
      return;
    case 4:
      sendCmd("AT+NETCLOSE");    // and the stale packet session
      snooze(800, 5);
      return;
    case 5:
    default:
      clearResp();               // discard CLOSE/ERROR chatter, resume polls
      armDeadline(30000);
      _step = 0;
      return;
  }
}

void Sim7600::svcCheckSim() {
  switch (_step) {
    case 0:
      clearResp();
      sendCmd("ATE0");           // echo off (parsers assume no echo from here)
      armDeadline(2000);
      _step = 1;
      break;
    case 1:
      pumpResp();
      if (respHas("OK")) { _tryCount = 0; _step = 2; }
      else if (expired()) {
        if (++_tryCount >= 3) {
          enterState((_pwrkey >= 0) ? M_HARD_RESET : M_WAIT_BOOT);
        } else {
          snooze(300, 0);
        }
      }
      break;
    case 2:
      clearResp();
      sendCmd("AT+CMEE=2");      // verbose errors ("already opened" matching)
      armDeadline(2000);
      _step = 3;
      break;
    case 3:
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) {
        _step = (_dtr >= 0) ? 4 : 6;
      }
      break;
    case 4:
      clearResp();
      sendCmd("AT&D1");          // DTR ON->OFF edge = escape to command mode
      armDeadline(2000);
      _step = 5;
      break;
    case 5:
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) _step = 6;
      break;
    case 6:
      clearResp();
      sendCmd("AT+CPIN?");
      armDeadline(5000);
      _step = 7;
      break;
    case 7:
      pumpResp();
      // NB: some SIMCom firmwares emit "+CPIN: NOT READY" during SIM init;
      // it contains "READY" and must not be taken as success.
      if (respHas("READY") && !respHas("NOT READY")) {   // "+CPIN: READY"
        enterState(M_WAIT_NET);
      } else if (respHas("NOT READY") || respHas("ERROR") || expired()) {
        // SIM not inserted / not ready yet / PIN-locked (unsupported).
        if (++_tryCount >= 10) {
          enterState((_pwrkey >= 0) ? M_HARD_RESET : M_WAIT_BOOT);
        } else {
          snooze(1000, 6);
        }
      }
      break;
    default: break;
  }
}

void Sim7600::svcWaitNet() {
  switch (_step) {
    case 0:
      clearResp();
      sendCmd("AT+CSQ");
      armDeadline(3000);
      _csqTries++;
      _step = 1;
      break;
    case 1:
      pumpResp();
      if (parseCsq()) {
        if (_rssi >= 5 || _csqTries >= 10) _step = 2;
        else snooze(1000, 0);    // weak/unknown: sample again
      } else if (expired()) {
        if (_csqTries >= 10) _step = 2;
        else snooze(1000, 0);
      }
      break;
    case 2:
      // Registration: alternate CEREG (authoritative on LTE) and CREG,
      // accept ,1 (home) or ,5 (roaming) from either.
      if (_regStartMs == 0) _regStartMs = millis();
      clearResp();
      sendCmd(_regUseCereg ? "AT+CEREG?" : "AT+CREG?");
      armDeadline(3000);
      _step = 3;
      break;
    case 3:
      pumpResp();
      if (regOk("+CEREG:") || regOk("+CREG:")) {
        enterState(M_PDP_CONFIG);
      } else if (respHas("OK") || respHas("ERROR") || expired()) {
        _regUseCereg = !_regUseCereg;
        if ((uint32_t)(millis() - _regStartMs) > 120000UL) {
          escalateRadio();       // stuck searching: radio reset
        } else {
          snooze(2000, 2);
        }
      }
      break;
    default: break;
  }
}

void Sim7600::svcPdpConfig() {
  switch (_step) {
    case 0: {
      clearResp();
      String c = String("AT+CGDCONT=1,\"IP\",\"") + _cfg.apn + "\"";
      sendCmd(c.c_str());
      armDeadline(5000);
      _step = 1;
      break;
    }
    case 1:
      pumpResp();
      if (respHas("OK")) { _tryCount = 0; _step = 2; }
      else if (respHas("ERROR") || expired()) {
        if (++_tryCount >= 3) escalateRadio();
        else snooze(500, 0);
      }
      break;
    case 2:
      clearResp();
      sendCmd("AT+CIPTIMEOUT=30000,15000,10000");
      armDeadline(3000);
      _step = 3;
      break;
    case 3:
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) _step = 4;  // non-fatal
      break;
    case 4:
      clearResp();
      sendCmd("AT+CIPMODE=1");   // transparent mode -- MUST precede NETOPEN
      armDeadline(3000);
      _step = 5;
      break;
    case 5:
      pumpResp();
      if (respHas("OK")) {
        enterState(M_NETOPEN);
      } else if (respHas("ERROR") || expired()) {
        // Usually means the IP stack is already open from a stale session:
        // CIPMODE is rejected while NETOPEN.  Close it and retry.
        if (++_tryCount >= 4) { escalateRadio(); break; }
        clearResp();
        sendCmd("AT+NETCLOSE");
        armDeadline(12000);
        _step = 6;
      }
      break;
    case 6:
      pumpResp();
      if (respHas("+NETCLOSE") || respHas("OK") || respHas("ERROR") || expired()) {
        snooze(500, 4);          // retry CIPMODE=1
      }
      break;
    default: break;
  }
}

void Sim7600::svcNetopen() {
  switch (_step) {
    case 0:
      clearResp();
      sendCmd("AT+NETOPEN");
      armDeadline(35000);        // matches AT+CIPTIMEOUT netopen budget
      _step = 1;
      break;
    case 1:
      pumpResp();
      if (respHas("+NETOPEN: 0")) {
        enterState(M_CONNECTING);
        break;
      }
      // "already opened" arrives as "+IP ERROR: Network is already opened"
      // with CMEE=2; the generic ERROR test covers it, listed for clarity.
      if (respHas("already opened") || respHas("+NETOPEN: 1") ||
          respHas("ERROR") || expired()) {
        if (++_tryCount > 3) { escalateRadio(); break; }
        clearResp();
        sendCmd("AT+NETCLOSE");  // tolerate-and-retry per spec
        armDeadline(12000);
        _step = 2;
      }
      break;
    case 2:
      pumpResp();
      if (respHas("+NETCLOSE") || respHas("OK") || respHas("ERROR") || expired()) {
        // Bench-proven on Ncell: NETOPEN keeps failing (+NETOPEN: 1) after a
        // CGDCONT APN change until the module detaches/re-attaches, because it
        // auto-attached at powerup with the stale context.  A CGATT bounce
        // fixes it in seconds; without it we would burn all 3 retries and a
        // CFUN radio reset (1-2 min) on every modem cold boot.
        clearResp();
        sendCmd("AT+CGATT=0");
        armDeadline(15000);
        _step = 3;
      }
      break;
    case 3:
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) {
        clearResp();
        sendCmd("AT+CGATT=1");
        armDeadline(30000);
        _step = 4;
      }
      break;
    case 4:
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) {
        snooze(2000, 0);         // settle after re-attach, then NETOPEN again
      }
      break;
    default: break;
  }
}

void Sim7600::svcConnecting() {
  if (_step == 0) {
    clearResp();
    _closedPos = 0;
    _closedSeen = false;
    String c = String("AT+CIPOPEN=0,\"TCP\",\"") + _cfg.host + "\"," + String(_cfg.port);
    sendCmd(c.c_str());
    armDeadline(20000);          // CIPOPEN budget is 15 s (+CIPTIMEOUT) + margin
    _step = 1;
    return;
  }
  pumpResp();
  int r = checkConnectLine();
  if (r == 1) {
    sendTokenLine();             // auth line first, before any MAVLink bytes
    onConnectEstablished(false);
  } else if (r == -1 || expired()) {
    declareDead();               // counts as a ladder attempt
  }
}

void Sim7600::svcConnected() {
  // <2 ms guaranteed: flags and timers only, no UART access.
  if (_forceDead) {
    _forceDead = false;
    startEscape(ESC_FORCE);
    return;
  }
  if (_closedSeen) {
    // Remote closed the socket: the modem printed CLOSED and dropped back to
    // command mode by itself -- no escape needed, straight to the ladder.
    _closedSeen = false;
    declareDead();
    return;
  }
  if ((uint32_t)(millis() - _lastInboundMs) > (uint32_t)LINK_DEAD_MS) {
    // Relay keepalives should tick ~1 Hz; silence this long is suspicious,
    // but transparent mode gives no local proof -- escape and ask the modem.
    startEscape(ESC_VERIFY);
  }
}

void Sim7600::startEscape(EscapeWhy why) {
  _connected = false;            // sketch stops writing; ring buffers uplink
  _verifying = true;
  _escWhy = why;
  _escStartMs = millis();
  _state = M_CONNECTING;         // reported state while the link is in doubt
  _tryCount = 0;
  clearResp();
  if (_dtr >= 0) {
    digitalWrite(_dtr, HIGH);    // AT&D1: ON->OFF edge requests command mode
    snooze(150, 1);
  } else {
    _step = 10;                  // "+++" path with guard times
  }
}

void Sim7600::svcVerify() {
  uint32_t now = millis();
  switch (_step) {
    case 1:                      // end of DTR pulse
      digitalWrite(_dtr, LOW);   // re-assert for the eventual return to data
      armDeadline(2000);         // window for the escape's own "OK"
      snooze(100, 2);
      break;
    case 10: {
      // Guard 1: >=1.1 s of OUR silence before "+++".  Reference is whichever
      // is more recent: the last uplink write or the escape start.
      uint32_t sinceTx = now - _lastTxMs;
      uint32_t sinceEsc = now - _escStartMs;
      uint32_t quiet = (sinceTx < sinceEsc) ? sinceTx : sinceEsc;
      if (quiet >= 1150UL) {
        _ser->print("+++");      // no CR, per escape spec
        _lastTxMs = now;
        armDeadline(2500);       // window for the escape's own "OK"
        snooze(1150, 2);         // guard 2 after the sequence
      }
      break;
    }
    case 2: {
      // Both escape flavors make the modem print "OK" when it drops to
      // command mode (on "+++" it lands ~1 s after the sequence, i.e. during
      // our guard-2 snooze).  Consume it HERE: if it leaked into the probe
      // phase, the stale "OK" would be mistaken for the AT+CIPOPEN? verdict
      // and a live socket would be torn down -- ATO resume never taken.
      pumpResp();
      if (respHas("OK") || respHas("ERROR") || expired()) {
        // Flush any pre-escape data-mode leftovers (binary MAVLink can
        // legally contain "OK"/"ERROR") so the probe reads a clean slate.
        int guard = 4096;
        while (guard-- > 0 && _ser->available() > 0) _ser->read();
        clearResp();
        if (_escWhy == ESC_FORCE) {
          // Forced reconnect: no point querying, tear it down.
          declareDead();
          break;
        }
        sendCmd("AT+CIPOPEN?");
        armDeadline(5000);
        _step = 3;
      }
      break;
    }
    case 3:
      pumpResp();
      // Open socket 0 lists as: +CIPOPEN: 0,"TCP","<ip>",<port>,...
      // A closed slot lists as a bare "+CIPOPEN: 0".  Check the open form
      // BEFORE OK -- both arrive in the same response.
      if (respHas("+CIPOPEN: 0,\"TCP\"")) {
        clearResp();
        sendCmd("ATO");          // false alarm: resume transparent mode
        armDeadline(5000);
        _step = 4;
      } else if (respHas("OK") || respHas("ERROR") || expired()) {
        declareDead();           // socket gone (or modem mute): reconnect
      }
      break;
    case 4: {
      pumpResp();
      int r = checkConnectLine();  // ATO answers CONNECT; tail bytes -> carry
      if (r == 1) {
        onConnectEstablished(true);  // resumed: same TCP conn, no token resend
      } else if (r == -1 || expired()) {
        declareDead();
      }
      break;
    }
    default: break;
  }
}

void Sim7600::svcBackoff() {
  if (_step == 0) {
    if ((int32_t)(millis() - _backoffUntil) < 0) return;   // still backing off
    // Route by ladder tier.
    if (_attempt >= 10) {
      if (_pwrkey >= 0) { enterState(M_HARD_RESET); return; }
      _step = 6;                 // no PWRKEY wired: repeat the CFUN tier
      return;
    }
    if (_attempt >= 7) { _step = 6; return; }   // soft reset tier
    if (_attempt >= 4) { _step = 3; return; }   // NETCLOSE rebuild tier
    _step = 1;                                  // socket-only tier
    return;
  }
  switch (_step) {
    // ---- tier 1-3: close socket, reopen ----
    case 1:
      clearResp();
      sendCmd("AT+CIPCLOSE=0");  // errors expected if already closed: ignored
      armDeadline(4000);
      _step = 2;
      break;
    case 2:
      pumpResp();
      if (respHas("+CIPCLOSE") || respHas("OK") || respHas("ERROR") || expired()) {
        enterState(M_CONNECTING);
      }
      break;
    // ---- tier 4-6: tear down the IP stack, rebuild ----
    case 3:
      clearResp();
      sendCmd("AT+CIPCLOSE=0");
      armDeadline(3000);
      _step = 4;
      break;
    case 4:
      pumpResp();
      if (respHas("+CIPCLOSE") || respHas("OK") || respHas("ERROR") || expired()) {
        clearResp();
        sendCmd("AT+NETCLOSE");
        armDeadline(12000);
        _step = 5;
      }
      break;
    case 5:
      pumpResp();
      if (respHas("+NETCLOSE") || respHas("OK") || respHas("ERROR") || expired()) {
        // Rebuild through PDP_CONFIG: re-asserting CGDCONT/CIPTIMEOUT/CIPMODE
        // is free and guards against lost mode settings.
        enterState(M_PDP_CONFIG);
      }
      break;
    // ---- tier 7-9: modem soft reset ----
    case 6:
      clearResp();
      sendCmd("AT+CFUN=1,1");
      armDeadline(10000);
      _step = 7;
      break;
    case 7:
      pumpResp();
      if (respHas("OK") || respHas("RDY") || expired()) {
        enterState(M_WAIT_BOOT); // full re-init; attempt counter preserved
      }
      break;
    default: break;
  }
}

void Sim7600::svcHardReset() {
  switch (_step) {
    case 0:
      if (_pwrkey < 0) {         // cannot hard-cycle: just retry boot polling
        snooze(5000, 5);
        break;
      }
      digitalWrite(_pwrkey, LOW);   // >=2.5 s LOW = power OFF a running modem
      snooze(3000, 1);
      break;
    case 1:
      digitalWrite(_pwrkey, HIGH);
      snooze(2000, 2);           // let the shutdown complete
      break;
    case 2:
      digitalWrite(_pwrkey, LOW);   // >=100 ms LOW = power ON
      snooze(500, 3);
      break;
    case 3:
      digitalWrite(_pwrkey, HIGH);
      snooze(15000, 4);          // boot takes a while before URCs appear
      break;
    case 4:
      _attempt = 0;              // ladder tier 10+ resets the counter
      enterState(M_WAIT_BOOT);
      break;
    case 5:
      enterState(M_WAIT_BOOT);
      break;
    default: break;
  }
}
