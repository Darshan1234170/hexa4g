# SIM7600G-H AT Command Reference (HEXA4G)

This is the annotated bring-up transcript the ESP32 firmware (`sim7600.cpp`)
automates, written out so you can drive the modem **by hand** over a USB-UART
adapter when debugging. If the firmware misbehaves, reproduce the sequence
manually first -- it separates "modem/SIM/carrier problem" from "firmware
problem" in minutes.

**Manual setup:** USB-UART (3.3 V logic) to the modem's TXD/RXD/GND, terminal
at **115200 8N1**. Send `\r\n` line endings. Keep echo on (`ATE1`) for manual
work if you prefer -- the firmware uses `ATE0`.

**Shortcut:** if the modem's USB port is plugged into the PC (SimTech drivers
installed), `python tools\modem_check.py` runs the SIM/signal/registration
half of this transcript automatically over the USB AT port and prints verdict
hints -- no USB-UART adapter needed.

Conventions below: `>>` is what you type, `<<` is what the modem answers.
`URC` = Unsolicited Result Code (the modem speaks without being asked).

---

## 1. Boot

Power the modem from its **own 5 V / 3 A+ supply** (never USB -- see
[WIRING.md](WIRING.md); a starved supply resets the modem exactly at network
registration and perfectly imitates a firmware bug).

On a clean boot the modem emits URCs (order can vary, some may be absent
depending on firmware config):

```
<< RDY
<< +CPIN: READY
<< SMS DONE
<< PB DONE
```

- `RDY` -- baseband up, UART alive.
- `+CPIN: READY` -- SIM detected and unlocked.
- `SMS DONE` / `PB DONE` -- SMS storage / phonebook init finished. The modem
  is fully ready only after these.

**Fallback if you see no URCs** (already-booted modem, or URCs disabled):
poll `AT` once per second until you get `OK`, for at most 30 s. The firmware
does exactly this.

```
>> AT
<< OK
```

## 2. Basic configuration

```
>> ATE0
<< OK
```
Echo off -- essential for machine parsing (otherwise every command comes back
mixed into the response).

```
>> AT+CMEE=2
<< OK
```
Verbose error strings: failures report `+CME ERROR: <text>` instead of a bare
`ERROR`. This turns "it failed" into "SIM not inserted".

```
>> AT&D1
<< OK
```
Only if the DTR line is wired (the firmware skips this when
`PIN_MODEM_DTR = -1`): a DTR ON->OFF edge escapes transparent data mode back
to AT commands (used later, Section 6 Method B).

```
>> AT+CPIN?
<< +CPIN: READY
<< OK
```
Must be `READY`. `SIM PIN` means the SIM has a PIN set (remove it in a phone
-- the firmware does not do PIN entry). `+CME ERROR: SIM not inserted` means
exactly that, or a dirty/misseated SIM tray.

## 3. Signal and registration

```
>> AT+CSQ
<< +CSQ: 18,99
<< OK
```
First number is RSSI, raw 0-31 (99 = unknown):
- 0-9: marginal to unusable (below -93 dBm)
- 10-14: usable
- 15-25: good
- 26-31: excellent
The firmware retries until RSSI >= 5 or 10 tries. If you sit at 99 or 0-4,
fix the antenna/location before debugging anything else.

```
>> AT+CREG?
<< +CREG: 0,1
<< OK
>> AT+CEREG?
<< +CEREG: 0,1
<< OK
```
Second field is the registration status; accept **1** (registered, home) or
**5** (registered, roaming).

> **Gotcha:** on LTE the authoritative answer is `+CEREG?` (EPS/LTE
> registration). A device that polls only `AT+CGREG?` (2G/3G packet
> registration) can wait forever on an LTE-only network -- CGREG may never
> report registered even though data works fine. The firmware alternates the
> two polls (CEREG first) and accepts registration from **either** CREG or
> CEREG. Status `2` = still searching
> (wait); `3` = registration denied (SIM/plan problem -- check with carrier);
> `0` = not searching (usually antenna or RF off).

## 4. PDP context and TCP stack configuration

```
>> AT+CGDCONT=1,"IP","web"
<< OK
```
Defines PDP context 1 with the carrier APN (`web` is the NTC default --
substitute your carrier's). Wrong APN typically shows up later as `NETOPEN`
failing or an IP of 0.0.0.0.

```
>> AT+CIPTIMEOUT=30000,15000,10000
<< OK
```
TCP stack timeouts in ms: `<netopen>,<cipopen>,<send>`.
- 30000 -- max wait for the PDP/network stack to come up.
- 15000 -- max wait for a TCP connect (SYN -> established). Raise to 20-30 s
  if your relay is far away (intercontinental VPS); lower values make the
  reconnect ladder snappier but false-fail on slow networks.
- 10000 -- max block on a send. In transparent mode this matters less, but
  it bounds how long a dead link can stall the pipe.

```
>> AT+CIPMODE=1
<< OK
```
**Transparent (data) mode.** After a successful connect, the UART becomes a
raw byte pipe to the TCP socket -- no `AT+CIPSEND` framing, binary-safe both
directions. **MUST be issued before `AT+NETOPEN`** -- the mode is latched
when the stack starts; setting it after NETOPEN has no effect until the next
NETOPEN.

## 5. Open the network and the socket

```
>> AT+NETOPEN
<< OK
<< +NETOPEN: 0
```
Starts the TCP/IP stack on the PDP context. `+NETOPEN: 0` = success (may
arrive a few seconds after the `OK`).

If you instead get `+IP ERROR: Network is already opened` (common after a
soft reset or a previous session): issue `AT+NETCLOSE`, wait for
`+NETCLOSE: 0`, and retry `AT+NETOPEN`. The firmware tolerates this case
automatically.

```
>> AT+CIPOPEN=0,"TCP","203.0.113.10",5701
<< CONNECT 115200
```
Opens TCP socket 0 to the relay. Hostnames work too -- the modem resolves
DNS itself (`AT+CIPOPEN=0,"TCP","myrelay.duckdns.org",5701`).

> **Transparent-mode success is `CONNECT 115200` -- NOT `+CIPOPEN: 0,0`.**
> The `+CIPOPEN` URC is the *command-mode* (CIPMODE=0) success response.
> Code (or a human) waiting for `+CIPOPEN` in transparent mode will time out
> on a perfectly good connection. Failure is reported as `CONNECT FAIL`
> (unreachable host, refused port, or the CIPTIMEOUT connect timer expiring).

**From the `CONNECT` onward, every byte you type goes to the relay and every
byte the relay sends appears on the UART.** The firmware immediately sends
the auth line through the pipe:

```
HEXA4G-KEY hexa4g\n
```

and only then marks the link connected. (Testing by hand: type that line --
with a real newline -- before expecting the relay to keep the socket open
when its AUTH_TOKEN is set.)

## 6. Escaping data mode, checking the socket, resuming

Two ways out of transparent mode back to AT commands:

**Method A -- `+++` guard sequence** (always available):
1. Send nothing for >= 1100 ms.
2. Send `+++` (three plus signs, **no CR/LF**).
3. Send nothing for >= 1100 ms.
4. Modem answers `OK` -- you are in command mode; the socket stays open.

The guard silences are mandatory. Any traffic inside the guard window (in
either direction of your typing) makes the modem treat `+++` as data.

**Method B -- DTR edge** (only if DTR is wired and `AT&D1` was set during
init, which the firmware does): DTR is normally held **asserted** (pin low)
to stay in data mode; **de-assert it (drive the pin high) for ~150 ms**, then
re-assert. The ON->OFF edge drops the modem to command mode. Faster than
`+++` and cannot be confused by payload bytes that happen to contain `+++`.
This is exactly the pulse the firmware generates.

Once in command mode, check whether the socket is actually still alive:

```
>> AT+CIPOPEN?
<< +CIPOPEN: 0,"TCP","203.0.113.10",5701,-1
<< +CIPOPEN: 1
<< ...
<< OK
```
A row for socket 0 showing the remote endpoint = still open -> resume with:

```
>> ATO
<< CONNECT 115200
```
back in the pipe, nothing lost. If socket 0's row is empty (`+CIPOPEN: 0`
with no parameters), the connection is gone -> reconnect (Section 8).

This escape -> query -> ATO-or-reconnect dance is exactly what the firmware
does when its inbound-idle timer fires (no bytes from the relay for 8 s; the
relay guarantees a 1 Hz keepalive heartbeat, so 8 s of silence is genuinely
suspicious).

## 7. Drop indications (what the modem tells you, and what it means)

| Indication | Mode | Meaning |
|---|---|---|
| `\r\nCLOSED\r\n` appears in the byte stream | transparent | The remote end closed the socket (relay shut down, or relay replaced this drone connection with a newer one). The modem drops back to command mode by itself. On seeing this pattern the firmware declares the link dead and goes straight to the reconnect ladder (no escape needed -- the modem is already in command mode; the ladder's first rung closes and re-opens the socket). **Caution:** the pattern is plain bytes -- binary MAVLink could theoretically contain it -- so the firmware never strips it from the data path; the bytes still reach the FC verbatim. (The `AT+CIPOPEN?` verify dance of Section 6 is used for the *silent* failure mode below, not for CLOSED.) |
| `+IPCLOSE: 0,<reason>` | command | Socket 0 closed. Reasons: `1` remote closed (FIN), `2` reset (RST), `3` PDP/bearer lost, `4` other/timeout. |
| `+NETCLOSE: <n>` unsolicited | either | The whole TCP/IP stack went down (bearer loss, `AT+CFUN` change). Requires full NETOPEN rebuild, not just CIPOPEN. |
| `+CIPEVENT: NETWORK CLOSED UNEXPECTEDLY` | either | Carrier tore down the PDP context. Full rebuild required. |
| **Nothing at all** | transparent | **The most common failure on CGNAT -- see below.** |

### The CGNAT silent drop

Mobile carriers put SIMs behind Carrier-Grade NAT. The carrier's NAT box
keeps a mapping (modem's private ip:port <-> public ip:port) only while it
considers the flow "active". When it expires the mapping (typical idle
timeouts: 30 s - 5 min; some carriers expire even *active* long-lived flows),
**no FIN or RST is sent to the modem**. The modem believes the socket is
open; sends disappear into a black hole; nothing ever arrives again. No URC
will ever fire.

This is why the system has two defenses, and why both live where they live:

1. **The relay sends a 1 Hz keepalive heartbeat toward the drone.** Constant
   inbound traffic keeps the CGNAT mapping refreshed even when Mission
   Planner is closed.
2. **The firmware runs an inbound-idle timer** (`LINK_DEAD_MS` = 8000 ms).
   Because #1 guarantees ~1 Hz inbound when the link is genuinely alive,
   8 s of silence means the path is dead regardless of what the modem
   thinks -- escape, verify, reconnect.

If you are debugging by hand and the pipe "just went quiet": that is not a
hang, that is CGNAT. Escape with `+++`, `AT+CIPCLOSE=0`, reopen.

## 8. Teardown and reset ladder

Clean teardown (also the first rungs of the firmware's reconnect ladder):

```
>> AT+CIPCLOSE=0        close socket 0 (ignore errors if already dead)
<< +CIPCLOSE: 0,0
>> AT+NETCLOSE          stop the TCP/IP stack
<< +NETCLOSE: 0
```

Escalations when reopening keeps failing:

```
>> AT+CFUN=1,1
```
Soft reset -- full radio restart, ~15-25 s, then the boot URCs of Section 1
replay. (The firmware uses this at reconnect attempts 7-9.)

**Hardware reset:** a full power cycle needs TWO pulses -- hold PWRKEY low
for 3 s (>= 2.5 s = power OFF a running modem), release it for ~2 s so the
shutdown completes, then pulse it low again for ~500 ms (power ON), and wait
~15 s for the Section 1 boot URCs. A single 3 s pulse alone would leave a
running modem switched OFF. This two-pulse sequence is what the firmware
performs at reconnect attempt 10+ -- the last resort, recovers even a wedged
baseband.

## 9. Why the Pixhawk cannot drive the modem directly

A reasonable question: TELEM2 speaks UART, the SIM7600 speaks UART -- why is
there an ESP32 in the middle?

Because the stock SIM7600 firmware has **no persisted TCP connection
profile**. Out of the box the modem boots into AT command mode and does
nothing until a host executes the entire Section 1-5 sequence: wait for
boot, check SIM, wait for registration, configure the PDP context, set
transparent mode, NETOPEN, CIPOPEN -- and then *stays on duty* to detect
drops (Section 7) and run the reconnect ladder (Section 8). ArduPilot on the
Pixhawk emits MAVLink bytes; it has no AT scripting engine and cannot do any
of that.

Commercial "4G DTU / transparent serial-to-LTE" products that *do* work as
plug-in serial pipes use **different, customized firmware** with a stored
auto-dial profile burned in -- they are not a stock SIM7600 behaving
differently, they are a different product. With a stock module, something
must be the AT-driving host. In this system that something is the ESP32,
which also contributes buffering, uplink pacing, the dead-link timer, and a
USB config CLI -- see the project [README](../README.md).
