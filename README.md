# HEXA4G -- 4G MAVLink Telemetry for a Hexacopter

Long-range telemetry for a Pixhawk 2.4.8 hexacopter over the cellular
network: full bidirectional Mission Planner control (including mission
upload) plus a live read-only web dashboard, with the drone dialing OUT
through carrier CGNAT to a relay server you run.

```
                                  AIRCRAFT
  +-----------------+  UART   +---------------+  UART/AT  +--------------+
  |  Pixhawk 2.4.8  |<------->|    ESP32      |<--------->|  SIM7600G-H  |
  |  TELEM2         | MAVLink |    bridge     |transparent|  4G modem    |
  |  115200 8N1     |         | ring buffer + |  TCP pipe |  dials OUT   |
  +-----------------+         | reconnect FSM |           +------+-------+
                              +---------------+                  |
                                                            ( internet /
                                                             carrier CGNAT )
                                                                  |
                                  GROUND                          v
  +-----------------+  TCP    +--------------------------------------------+
  | Mission Planner |<------->|  relay.py (Windows PC / VPS)               |
  | TCP client to   |  :5760  |  :5701 drone dial-in (auth token line)     |
  | 127.0.0.1:5760  |         |  :5760 GCS server (verbatim byte pipe)     |
  +-----------------+         |  :8080 HTTP dashboard + WebSocket (/ws)    |
                              |  1 Hz keepalive HB -> drone (CGNAT refresh)|
  +-----------------+  HTTP/  +--------------------------------------------+
  |  Web dashboard  |<--WS--------------^
  |  (read-only)    |   :8080   telemetry tee (never writes uplink)
  +-----------------+
```

## The three components

1. **ESP32 bridge firmware** (`firmware/hexa4g_bridge/`) -- Arduino sketch
   for ESP32-S3 (primary) or classic ESP32 (fallback). Shovels bytes between
   the flight controller UART and the SIM7600 in transparent TCP mode,
   drives the modem's entire AT bring-up and a 10-stage reconnect ladder,
   detects dead links via an inbound-idle timer, buffers telemetry through
   outages, and offers a USB serial CLI (`set host ...`, `save`) so
   server/APN changes never need a reflash.

2. **Relay server** (`server/relay.py`) -- single-file Python 3.9 asyncio
   server. Accepts the drone's authenticated dial-in on :5701, serves
   Mission Planner (and any number of GCS clients) on :5760 as a verbatim
   byte pipe, and tees the downlink through a pymavlink parser to feed the
   dashboard on :8080. Sends the 1 Hz keepalive heartbeat that both feeds
   the bridge's dead-link timer and keeps the carrier CGNAT mapping alive
   when no GCS is connected.

3. **Web dashboard** (`server/www/`) -- dark ground-station page served by
   the relay: artificial horizon, Leaflet map with breadcrumb trail,
   battery/GPS/link panels, live STATUSTEXT log. Read-only by design -- it
   can never inject uplink traffic.

Plus **tools** (`tools/`): `fake_drone.py` (simulated MAVLink drone that
dials the relay -- full bench loopback with zero hardware), `fake_esp32.py`
(bridges a running ArduPilot SITL to the relay), `modem_check.py` (probes a
SIM7600 over its USB AT port and reports SIM/signal/registration health),
and `test_e2e.py` (automated relay+fake-drone loopback acceptance test).

## QUICKSTART -- bench loopback (no hardware needed)

Three commands, three windows:

From the repository root:

```powershell
# 1. Start the relay
python server\relay.py

# 2. Start the simulated drone (dials into the relay like the real aircraft)
python tools\fake_drone.py

# 3. Open the dashboard...
start http://127.0.0.1:8080
```

...then connect Mission Planner: connection dropdown **TCP**, host
`127.0.0.1`, port `5760` (baud is ignored). You should see a live HUD in MP
and the dashboard simultaneously. Details and troubleshooting:
[docs/MISSION_PLANNER.md](docs/MISSION_PLANNER.md).

Before any field deployment, replace the default `AUTH_TOKEN` in
`server/relay.py` with a unique value and update the matching setting on the
ESP32 bridge (`set token ...`).

## Documentation

| Doc | Contents |
|---|---|
| [docs/WIRING.md](docs/WIRING.md) | Pinouts (S3 + classic), power architecture, UART level check, RF placement rules |
| [docs/SETUP.md](docs/SETUP.md) | PC/relay setup, firewall rule, CGNAT decision tree (port-forward / ngrok / VPS), firmware flashing |
| [docs/MISSION_PLANNER.md](docs/MISSION_PLANNER.md) | FC parameters (with the SRx-mapping gotcha), MP connect steps, bench acceptance checklist |
| [docs/AT_REFERENCE.md](docs/AT_REFERENCE.md) | Annotated SIM7600 AT transcript for manual debugging, drop URCs, the CGNAT silent-drop explanation |
| [firmware/hexa4g_bridge/README.md](firmware/hexa4g_bridge/README.md) | Firmware build/flash notes and config CLI reference |

## Status -- read before wiring anything

The software chain (firmware, relay, dashboard, fake-drone loopback) is
buildable and bench-testable as-is. **Hardware bring-up is deliberately
gated on [docs/WIRING.md](docs/WIRING.md):** before connecting the modem to
the ESP32 you must (a) measure the breakout's TXD idle voltage (a natively
1.8 V module without a level shifter will be damaged by / damage 3.3 V
UART), and (b) build the dedicated 5 V / 3 A+ BEC supply -- a SIM7600 on a
starved supply brown-out-resets during LTE TX bursts at exactly the moment
of network registration, which looks precisely like a firmware bug and has
burned many days of many people. Do the level and power checks first; then
run the full bench acceptance checklist in
[docs/MISSION_PLANNER.md](docs/MISSION_PLANNER.md) -- props off -- before
any flight.
