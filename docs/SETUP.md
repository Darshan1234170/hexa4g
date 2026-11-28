# HEXA4G PC and Network Setup

How to run the relay server on the Windows 11 PC, make it reachable from the
drone's 4G modem, and point the firmware at it.

Read this after the hardware is wired (`docs\WIRING.md`). Mission Planner
specifics and FC parameters live in `docs\MISSION_PLANNER.md`.

---

## 1. Prerequisites (already satisfied on this PC)

| Component            | Status                                              |
|----------------------|-----------------------------------------------------|
| Python 3.9.13        | Installed, on PATH as `python`                      |
| pymavlink            | Installed                                           |
| aiohttp 3.13.5       | Installed                                           |
| Mission Planner      | Installed                                           |
| ngrok                | NOT installed (only needed for the bench path, Sec. 5.3) |

No further pip installs are required. If you move to a fresh machine:
`python -m pip install pymavlink aiohttp`.

---

## 2. Starting the relay

From a PowerShell window:

```powershell
cd C:\Users\ACER\Hexa4G
python server\relay.py
```

The relay opens three listeners:

| Port | Who connects                            | Direction                     |
|------|-----------------------------------------|-------------------------------|
| 5701 | The drone (SIM7600 dials in)            | must be reachable from internet |
| 5760 | Mission Planner (TCP client)            | local PC only                 |
| 8080 | Web dashboard (browser) + /ws + /api/state | local PC (LAN optional)    |

Quick local checks once it is running:

- Dashboard: open `http://localhost:8080` in a browser.
- Mission Planner: connection type **TCP**, host `127.0.0.1`, port `5760`.
  (Mission Planner is always the TCP *client*; the relay listens.)
- End-to-end without hardware: run `python tools\fake_drone.py` (simulated
  drone that dials in and streams telemetry) in a second window and watch
  the dashboard come alive. (Note: `tools\fake_esp32.py` is a different
  tool -- it bridges a running ArduPilot SITL to the relay; with no SITL
  listening it just logs a link error and redials every 2 s, exiting only
  with `--once`.)

The relay authenticates the drone with a one-line token (`hexa4g` by
default, `AUTH_TOKEN` constant at the top of `server\relay.py`). If you
change it, change the firmware token too (Sec. 6).

---

## 3. Windows Firewall rule (required for real drone connections)

Windows blocks unsolicited inbound TCP by default. Allow port 5701 once, from
an **elevated** (Run as administrator) PowerShell:

```powershell
New-NetFirewallRule -DisplayName MAVRelay -Direction Inbound -Protocol TCP -LocalPort 5701 -Action Allow
```

Ports 5760 and 8080 need no rule while Mission Planner and the browser run on
this same PC. If you want to view the dashboard from a phone on the same LAN,
add an equivalent rule for 8080.

---

## 4. How the drone reaches the PC (concept)

The drone **always dials OUT** -- the SIM7600 opens a TCP connection to
`host:5701`. Mobile carriers use CGNAT (carrier-grade NAT), so the drone can
never accept inbound connections; that is fine, the architecture never needs
it. The only question is: **what public endpoint routes to your relay's port
5701?** Work through the decision tree below.

---

## 5. Connectivity decision tree

### 5.1 Step one: is your home internet behind CGNAT?

Compare your router's WAN IP with what the internet sees:

1. Log into your router and note the WAN/Internet IP address.
2. In PowerShell:

```powershell
(Invoke-WebRequest -UseBasicParsing ifconfig.me/ip).Content
```

Interpretation:

- **Router WAN IP == command output** and it is a normal public IP
  -> you have a real public IP. Use path **5.2** (port forward + DuckDNS).
- **Mismatch**, or the router WAN IP is in `100.64.0.0/10` (100.64.x.x -
  100.127.x.x) or `10.x.x.x` / `172.16-31.x.x` / `192.168.x.x`
  -> you are behind CGNAT. Ports cannot be forwarded to you. Use path
  **5.3** (ngrok, bench only) or **5.4** (VPS, permanent).

Note: many Nepali ISPs (and all mobile carriers) use CGNAT by default; some
ISPs will assign a public IP on request, sometimes for a small fee -- worth a
phone call before renting a VPS.

### 5.2 Path A -- public IP: router port-forward + DuckDNS (free, zero monthly cost)

1. **Port forward** on the router: external TCP `5701` -> this PC's LAN IP,
   internal port `5701`. Give the PC a DHCP reservation / static LAN IP so
   the rule does not break after a reboot.
2. **Dynamic DNS**, because home IPs change: create a free hostname at
   https://www.duckdns.org (e.g. `myhexa.duckdns.org`) and install their
   Windows updater or a scheduled task with their update URL so the hostname
   tracks your IP.
3. The SIM7600 resolves hostnames in `AT+CIPOPEN`, so the firmware can use
   the DuckDNS name directly -- no IP hardcoding:

   ```
   set host myhexa.duckdns.org
   set port 5701
   save
   ```

4. Test from OFF your LAN (e.g. phone hotspot) that the port is reachable
   before trusting it with the drone.

### 5.3 Path B -- CGNAT, quick bench tests: ngrok (free tier)

Good for bench bring-up only. **Caveats first:**

- Free tier assigns a **random host and port on every restart** -- you must
  update the firmware `host`/`port` (via USB CLI, Sec. 6) each session.
- Free tier has a **1 GB/month transfer cap** -- fine for bench MAVLink,
  not for routine flying.
- Added latency through ngrok's edge. Bench only; do not fly missions on it
  beyond initial validation.

Steps:

1. Download ngrok from https://ngrok.com/download (it is NOT currently
   installed on this PC), sign up for a free account, and run the
   `ngrok config add-authtoken <token>` command they give you.
2. Start the tunnel while the relay is running:

   ```powershell
   ngrok tcp 5701
   ```

3. ngrok prints something like `tcp://0.tcp.in.ngrok.io:14523 -> localhost:5701`.
   Point the firmware at that host and port:

   ```
   set host 0.tcp.in.ngrok.io
   set port 14523
   save
   ```

4. No firewall or router changes needed (ngrok dials out from the PC).

### 5.4 Path C -- permanent solution: cheap VPS (~5 USD/month)

Rent a small VPS in **Mumbai or Singapore** (closest low-latency regions to
Nepal; e.g. DigitalOcean, Vultr, Hetzner-adjacent providers). Two ways to use
it:

#### Option C1 (simplest): run the relay ON the VPS

1. Copy `server\` (relay.py + www\) to the VPS; install Python 3.9+ and
   `pip install pymavlink aiohttp`.
2. Open TCP 5701, 5760 and 8080 in the VPS firewall / cloud security group.
   Strongly consider restricting 5760 and 8080 to your home IP, or keeping
   them closed and reaching them through an SSH tunnel
   (`ssh -L 5760:localhost:5760 -L 8080:localhost:8080 user@vps`) -- 5760 is
   full drone control for anyone who can connect to it.
3. Run it persistently (tmux, or a systemd unit on Linux).
4. Firmware: `set host <vps-ip-or-dns>`, `set port 5701`, `save`.
5. Mission Planner on the PC connects as TCP client to `<vps>:5760`;
   dashboard at `http://<vps>:8080`.
6. Change `AUTH_TOKEN` in relay.py from the default and set the same token
   in the firmware -- the port is exposed to the whole internet.

#### Option C2: keep the relay on the PC, tunnel with frp

frp (https://github.com/fatedier/frp) forwards a VPS port to your PC through
an outbound connection -- CGNAT-proof, and everything (MP, dashboard) stays
local.

`frps.toml` on the VPS (server side; open TCP 7000 and 5701 there):

```toml
bindPort = 7000
auth.method = "token"
auth.token = "change-this-long-random-string"
```

Run: `./frps -c frps.toml`

`frpc.toml` on the Windows PC (client side; no inbound firewall needed for
frp itself, but keep the Sec. 3 rule so frpc can reach the local relay):

```toml
serverAddr = "203.0.113.10"      # your VPS public IP
serverPort = 7000
auth.method = "token"
auth.token = "change-this-long-random-string"

[[proxies]]
name = "hexa4g-drone"
type = "tcp"
localIP = "127.0.0.1"
localPort = 5701
remotePort = 5701
```

Run: `frpc.exe -c frpc.toml` (add it to Task Scheduler at logon for
persistence).

Firmware: `set host <vps-ip>`, `set port 5701`, `save`. The drone connects
to the VPS; frp delivers the stream to the relay on the PC; Mission
Planner still connects to `127.0.0.1:5760` locally.

**Recommendation:** 5.2 if your ISP gives you a public IP (free, lowest
latency); otherwise 5.4/C1 for the cleanest permanent setup. 5.3 only to
prove the chain works.

---

## 6. Pointing the firmware at your endpoint (no reflash needed)

The bridge has a line-based CLI on its USB serial port. Connect the ESP32 by
USB, open any serial terminal at **115200** (Arduino IDE Serial Monitor with
line ending "New Line", or PuTTY serial), then:

> The CLI executes a command only on a **newline (LF)** character. Arduino's
> "New Line" setting sends it; PuTTY's Enter key sends a bare CR by default,
> so in PuTTY press **Ctrl+J** after typing the command (or use a terminal
> that sends LF/CRLF on Enter).

```
show                      <- print current config
set host myhexa.duckdns.org
set port 5701
set apn web
set token hexa4g          <- must match AUTH_TOKEN in relay.py
save                      <- persists to flash (survives reboot/power loss)
reboot
status                    <- after reboot: state, RSSI, bytes, reconnects
```

`defaults` restores the compile-time values from `config.h` and clears the
saved copy in flash (follow with `reboot` to apply). Settings are stored in
ESP32 NVS (Preferences), so a firmware reflash of the same sketch keeps
them.

---

## 7. Nepal APN notes

The APN is set with `set apn <name>` (Sec. 6). Values below are the commonly
used ones -- **verify with the carrier**, as APNs change and some SIM plans
use different gateways:

| Carrier             | APN               | Notes                                   |
|---------------------|-------------------|-----------------------------------------|
| Nepal Telecom (NTC) | `web` or `ntnet`  | Try `web` first; older SIMs use `ntnet`. Verify with carrier. |
| Ncell               | `web`             | Verify with carrier.                    |

Also check with the carrier / your plan that plain outbound TCP is not
blocked (it normally is not), and confirm data balance -- MAVLink at these
rates is roughly 1-2 MB per 10 minutes of flight, well within small data
packs.

**PIN-locked SIMs are not supported.** The firmware never enters a SIM PIN
(`AT+CPIN?` must answer `READY`). If the SIM has a PIN lock, put it in a
phone and disable the PIN before using it in the modem.

---

## 8. Bring-up order (summary)

1. Start the relay: `python server\relay.py` (Sec. 2).
2. Add the firewall rule once (Sec. 3).
3. Pick and configure a reachability path (Sec. 5); test the port from
   outside your LAN.
4. Configure the firmware endpoint + APN + token over USB (Sec. 6).
5. Watch the ESP32 USB log: it should walk POWERUP -> ... -> CONNECTED and
   the relay console should log the drone connection and auth OK.
6. Open `http://localhost:8080` -- link badge goes CONNECTED, telemetry
   populates.
7. Connect Mission Planner to `127.0.0.1:5760` (TCP) -- see
   `docs\MISSION_PLANNER.md` for rates and first-connect expectations.
