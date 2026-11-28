// sim7600.h -- SIM7600G-H link driver for the HEXA4G MAVLink bridge (role B2).
//
// Drives the modem with AT commands into transparent (AT+CIPMODE=1) TCP mode,
// dials OUT to the relay server, sends the one-line auth token, then exposes
// the raw byte pipe through writeData()/readData().  All link supervision --
// remote "CLOSED" detection, inbound-idle suspicion probing, escape/resume,
// the reconnect ladder and PWRKEY hard cycling -- happens inside service().
//
// USAGE CONTRACT (see project SPEC):
//   * The caller owns the modem HardwareSerial: call setRxBufferSize() and
//     begin(MODEM_BAUD, SERIAL_8N1, PIN_MODEM_RX, PIN_MODEM_TX) BEFORE
//     Sim7600::begin().  This driver never (re)initializes the UART.
//   * Call service() on every loop() pass.  In non-connected states it may
//     spend up to ~100 ms per call; in M_CONNECTED it does flag/timer checks
//     only and returns in well under 2 ms (it never touches the UART there --
//     readData()/writeData() perform all connected-mode IO).
//   * writeData() is valid only while connected() is true.
//   * readData() must be called every loop while connected: besides draining
//     the modem it feeds the "\r\nCLOSED\r\n" scanner and the inbound-idle
//     dead-link timer.  The relay's 1 Hz keepalive HEARTBEAT guarantees
//     inbound bytes whenever the link is truly alive.
//   * dtrPin/pwrkeyPin may be -1 (unwired).  With DTR wired the driver sets
//     AT&D1 during init and escapes data mode with a DTR pulse; otherwise it
//     falls back to "+++" with the required >=1.1 s silent guard times.
//
// ASCII only in this file per project rules.

#ifndef HEXA4G_SIM7600_H
#define HEXA4G_SIM7600_H

#include <Arduino.h>
#include "config.h"

// Runtime modem/link configuration handed in by the sketch (from Preferences
// or the config.h DEFAULT_* fallbacks).
struct ModemConfig {
  String apn;
  String host;
  uint16_t port;
  String token;
};

// Public state machine states (contract -- names and order are fixed).
enum ModemState {
  M_POWERUP,      // pin setup / settle right after begin()
  M_WAIT_BOOT,    // waiting for boot URCs, AT-poll fallback
  M_CHECK_SIM,    // ATE0 / CMEE / AT&D1 / CPIN?
  M_WAIT_NET,     // CSQ sampling + CREG/CEREG registration polling
  M_PDP_CONFIG,   // CGDCONT / CIPTIMEOUT / CIPMODE=1
  M_NETOPEN,      // AT+NETOPEN (tolerates "already opened")
  M_CONNECTING,   // AT+CIPOPEN ... waiting for CONNECT (also shown while a
                  // suspected-dead link is being verified/escaped)
  M_CONNECTED,    // transparent pipe up, token sent
  M_BACKOFF,      // waiting out capped-exponential backoff, then ladder step
  M_HARD_RESET    // PWRKEY power cycle
};

class Sim7600 {
public:
  // ser must already be begun by the caller.  dtrPin/pwrkeyPin: -1 = unwired.
  void begin(HardwareSerial* ser, const ModemConfig& cfg, int dtrPin, int pwrkeyPin);

  // Drive the state machine.  Call every loop().
  void service();

  // True when the transparent pipe is up AND the auth token line was sent.
  bool connected() const;

  ModemState state() const;
  const char* stateName() const;

  // Last AT+CSQ raw value 0-31 sampled before connect; -1 unknown.
  int rssi() const;

  // Uplink bytes FC -> server.  Valid only when connected().  Returns bytes
  // actually queued (bounded by UART TX space -- never blocks).
  size_t writeData(const uint8_t* b, size_t n);

  // Downlink bytes server -> FC.  Drains the modem UART (plus any bytes that
  // arrived in the same burst as the CONNECT/ATO banner).  Returns count.
  size_t readData(uint8_t* b, size_t maxn);

  // External force-reconnect: on the next service() call the driver escapes
  // data mode and runs the reconnect ladder.  No-op unless connected.
  void noteLinkDead();

  // Number of successful RE-connects (successful connects minus the first).
  uint32_t reconnectCount() const;

private:
  // ---- tuning (internal) ----
  static const size_t RESP_BUF = 768;    // AT response accumulator
  static const size_t RESP_KEEP = 256;   // tail kept when accumulator fills
  static const size_t CARRY_BUF = RESP_BUF;  // data bytes glued to CONNECT
                                             // banner; == RESP_BUF so the
                                             // stash can never truncate them
  static const uint8_t STEP_WAIT = 250;  // reserved _step value: timed wait

  enum EscapeWhy { ESC_NONE, ESC_VERIFY, ESC_FORCE };

  // ---- helpers ----
  void enterState(ModemState s);
  void snooze(uint32_t ms, uint8_t nextStep);  // non-blocking delay via _step
  bool waiting();
  void sendCmd(const char* cmd);               // cmd + CR
  void pumpResp();                             // UART -> _resp (bounded)
  void clearResp();
  const char* respFind(const char* tok) const; // binary-safe substring find
  bool respHas(const char* tok) const;
  void armDeadline(uint32_t ms);
  bool expired() const;
  bool parseCsq();                             // needs a complete +CSQ line
  bool regOk(const char* prefix) const;        // ",1" or ",5" on that line
  void feedClosed(uint8_t c);                  // rolling CLOSED matcher
  void startEscape(EscapeWhy why);
  void declareDead();                          // attempt++, enter backoff
  void escalateRadio();                        // init hard-failure -> CFUN tier
  void beginBackoff();
  void onConnectEstablished(bool resumed);
  int checkConnectLine();                      // 0 pending, 1 ok, -1 fail
  void sendTokenLine();

  // ---- per-state service handlers ----
  void svcPowerup();
  void svcWaitBoot();
  void svcCheckSim();
  void svcWaitNet();
  void svcPdpConfig();
  void svcNetopen();
  void svcConnecting();
  void svcConnected();
  void svcBackoff();
  void svcHardReset();
  void svcVerify();                            // escape / CIPOPEN? / ATO

  // ---- members ----
  HardwareSerial* _ser = NULL;
  ModemConfig _cfg;
  int _dtr = -1;
  int _pwrkey = -1;

  ModemState _state = M_POWERUP;
  uint8_t _step = 0;
  uint8_t _stepAfterWait = 0;
  uint32_t _waitUntil = 0;
  uint32_t _deadline = 0;
  uint8_t _tryCount = 0;

  uint8_t _csqTries = 0;
  bool _regUseCereg = true;
  uint32_t _regStartMs = 0;
  int _rssi = -1;

  bool _connected = false;
  bool _verifying = false;
  EscapeWhy _escWhy = ESC_NONE;
  uint32_t _escStartMs = 0;
  bool _forceDead = false;

  uint32_t _attempt = 0;       // reconnect-ladder attempt counter
  uint32_t _connectCount = 0;  // successful fresh connects (not ATO resumes)
  bool _awaitInbound = false;  // ladder resets only after proven inbound
  uint32_t _backoffUntil = 0;

  uint32_t _lastInboundMs = 0;
  uint32_t _lastTxMs = 0;
  uint32_t _lastAtPollMs = 0;

  uint8_t _closedPos = 0;      // progress through "\r\nCLOSED\r\n"
  bool _closedSeen = false;

  uint8_t _resp[RESP_BUF + 1];
  size_t _respLen = 0;

  uint8_t _carry[CARRY_BUF];   // payload bytes that followed CONNECT banner
  size_t _carryLen = 0;
  size_t _carryPos = 0;
};

#endif // HEXA4G_SIM7600_H
