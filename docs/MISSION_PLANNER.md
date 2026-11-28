# Mission Planner and Flight Controller Setup (HEXA4G)

This document covers everything on the ground-control side of the 4G link:

1. Flight controller parameters (Pixhawk 2.4.8, Copter 3.5.7-era firmware)
2. Connecting Mission Planner through the relay
3. What to expect on first connect
4. The bench acceptance checklist (do NOT fly before completing it)

Wiring and power are covered in [WIRING.md](WIRING.md). Relay/PC setup is in
[SETUP.md](SETUP.md).

---

## 1. Flight controller parameters

Set these with Mission Planner (Config > Full Parameter List) over USB **before**
you ever try the 4G link. Write, then reboot the FC, then verify they stuck
(some forks silently reject unknown values -- see the GPS blending caveat below).

### 1.1 Serial port (TELEM2)

| Parameter          | Value | Meaning / rationale |
|--------------------|-------|---------------------|
| `SERIAL2_PROTOCOL` | `1`   | MAVLink1 on TELEM2. Start with 1; the ESP32 bridge and relay are transparent byte pipes and accept either framing, but MAVLink1 is the conservative choice on this 3.5-era Radiolink fork. You may try `2` (MAVLink2) later -- the fork's MAVLink2 behavior is **unverified**, so change it only after the MAVLink1 path is proven. |
| `SERIAL2_BAUD`     | `115` | 115200 baud. Must match `FC_BAUD` in the ESP32 firmware (`config.h`). |
| `BRD_SER2_RTSCTS`  | `0`   | Hardware flow control OFF. TELEM2 CTS/RTS pins are left unwired; with auto-detect enabled some boards wedge the port waiting for CTS. Force it off. |

### 1.2 Stream rates (SRx groups)

> **WARNING -- the SRx numbering gotcha (read this before touching SR params)**
>
> `SR0_*`, `SR1_*`, `SR2_*`... groups do **NOT** bind to serial port numbers.
> They bind to MAVLink-enabled ports in **DISCOVERY ORDER**. On this aircraft
> SERIAL1 is the GPS (SERIAL1_PROTOCOL=5), so it is *not* a MAVLink port.
> That makes TELEM2 the **2nd** MAVLink port in discovery order (USB is the
> 1st), which means TELEM2 is governed by **`SR1_*`**, not `SR2_*`.
>
> Because this mapping is easy to get wrong (and can shift if port protocols
> ever change), set **BOTH** `SR1_*` and `SR2_*` to identical values as
> insurance. The cost is nothing; the failure mode it prevents is "why is my
> telemetry 0.5 Hz over 4G".

Set both groups identically:

| Parameter (set for BOTH `SR1_` and `SR2_`) | Value | Streams carried |
|--------------------------------------------|-------|-----------------|
| `SRx_EXT_STAT`  | `2`  | SYS_STATUS, GPS_RAW_INT, battery -- 2 Hz |
| `SRx_POSITION`  | `3`  | GLOBAL_POSITION_INT -- 3 Hz (map + dashboard position) |
| `SRx_EXTRA1`    | `4`  | ATTITUDE -- 4 Hz (HUD / artificial horizon) |
| `SRx_EXTRA2`    | `4`  | VFR_HUD -- 4 Hz (speed, alt, climb, throttle) |
| `SRx_EXTRA3`    | `1`  | AHRS, HWSTATUS, terrain -- 1 Hz |
| `SRx_RAW_SENS`  | `1`  | Raw IMU/baro -- 1 Hz (keep low; bulky, useless in flight over 4G) |
| `SRx_RC_CHAN`   | `1`  | RC input/servo output -- 1 Hz |
| `SRx_RAW_CTRL`  | `0`  | Off |
| `SRx_PARAMS`    | `10` | Parameter emission rate -- helps the initial param download |
| `SRx_ADSB`      | `0`  | Off (no ADS-B receiver fitted) |

Total is roughly 1.5-2.5 KB/s downlink -- comfortable for a single 4G TCP
stream with headroom for STATUSTEXT bursts and mission transfers.

> **NOTE -- Mission Planner overrides SRx on connect.** MP sends
> `REQUEST_DATA_STREAM` messages when it connects, replacing your SRx values
> for the duration of the session. Make MP request the same rates: open
> **Config > Planner > Telemetry Rates** and set:
>
> - Attitude = **4**
> - Position = **3**
> - Mode/Status = **2**
> - RC = **1**
> - Sensor = **1**
>
> The SRx values still matter: they are what streams when MP is *not*
> connected (dashboard-only operation via the relay keepalive), and what an
> unexpected MP disconnect falls back to.

### 1.3 Failsafes

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| `FS_GCS_ENABLE` | `0` | GCS failsafe OFF. **RC is the primary control link** on this aircraft; 4G is telemetry. A 4G dropout (CGNAT remap, tower handover, congestion) must never trigger an autonomous reaction while the pilot has healthy RC in hand. Additionally, in Copter 3.5 the GCS failsafe only fires while under `RC_OVERRIDE` or GUIDED anyway -- so `0` costs nothing in normal RC flight. **Set `1` only for flights where the GCS actively commands the aircraft** (GUIDED-over-4G missions with no RC pilot as primary) -- in that case treat link loss as a real emergency and accept the RTL. |
| `FS_THR_ENABLE` | `1` | Throttle/RC failsafe ON. This is your actual safety net. |
| `FS_THR_VALUE`  | (verify) | **Bench-verify** this against your receiver's actual failsafe output: power the RC receiver, watch the throttle channel PWM in MP (Setup > Radio Calibration or Status tab), then switch the transmitter OFF and confirm the receiver's failsafe PWM drops **below** `FS_THR_VALUE`. If your receiver holds last-position on signal loss instead of dropping the pulse, reconfigure the receiver -- hold-last defeats the failsafe entirely. |
| `SYSID_MYGCS`   | `255` | Mission Planner's default source system ID. The FC only accepts RC overrides and some commands from this GCS ID. Leave at 255 unless you know why you are changing it. (The relay's 1 Hz keepalive heartbeat uses system ID 252 specifically so it is NOT mistaken for the GCS.) |

### 1.4 GPS (existing setup -- do not change, but read the caveat)

| Parameter | Value | Note |
|-----------|-------|------|
| `SERIAL1_PROTOCOL` | `5` | GPS on SERIAL1/TELEM1 (existing working setup -- this is why TELEM2 is the SR1 MAVLink port, see the warning above). |
| `GPS_TYPE`  | `1` | Auto |
| `GPS_TYPE2` | `1` | Auto (second SE100) |
| `GPS_AUTO_SWITCH` | `2` | Blend -- **with a caveat, below** |

> **CAVEAT -- GPS blending shipped in Copter 3.6.** `GPS_AUTO_SWITCH=2`
> (Blend) landed upstream in Copter 3.6; this aircraft runs a Radiolink
> 3.5-era fork. Set it, reboot, and **re-read the parameter**. If `2` does
> not stick (reads back as something else, or GPS status behaves oddly),
> fall back to `GPS_AUTO_SWITCH=1` (UseBest), which is fully supported in
> 3.5 and is a perfectly good dual-GPS strategy.
>
> **Upgrade path:** the clean long-term fix is flashing official ArduPilot
> Copter 4.x, target **Pixhawk1**, onto the 2.4.8 board. Use Mission
> Planner's Install Firmware page; if MP's firmware install times out or
> cannot identify the board (common with clone bootloaders), use
> **QGroundControl's** firmware flasher instead -- it is more tolerant of
> clone boards. After upgrading, revisit every parameter in this document
> (names and defaults change between 3.5 and 4.x).

---

## 2. Connecting Mission Planner through the relay

Mission Planner has **no TCP listen mode** -- it always connects outward as a
TCP client. The relay provides the server socket.

1. Start the relay on the PC: `python C:\Users\ACER\Hexa4G\server\relay.py`
2. Confirm the drone (or `tools\fake_drone.py` on the bench) has dialed in --
   the relay console logs the connection and auth result.
3. In Mission Planner, top-right connection area:
   - In the connection type dropdown (where COM ports appear), select **TCP**.
   - Click **Connect**.
   - Remote host: `127.0.0.1`  (or the relay PC's LAN IP if MP runs elsewhere)
   - Remote port: `5760`
   - The **baud rate dropdown is ignored** for TCP -- leave it at anything.
4. MP performs its normal handshake: heartbeat detection, then the full
   parameter download.

Multiple GCS clients may connect to port 5760 simultaneously (e.g. MP plus a
second laptop); all receive the downlink, and uplink from any of them is
forwarded to the drone. The web dashboard at `http://127.0.0.1:8080` is
read-only and does not count as a GCS client.

## 3. First-connect expectations over 4G

- **Parameter download takes 30-90 seconds.** This is normal: ~700+ params
  over a mobile link with 60-300 ms RTT. The progress bar may stall and
  resume as MP re-requests missed indices. **Do not disconnect/reconnect
  repeatedly** ("reconnect-spam") -- every reconnect restarts the download
  from scratch and each concurrent download competes for the same uplink.
- Expect the HUD to move with 0.3-1 s of latency. That is the 4G link, not a
  fault.
- **Mission upload is RTT-tolerant by design.** MP's mission protocol retries
  each item at 450 ms intervals up to 10 times, so RTT spikes merely slow the
  upload down -- they do not break it. A 10-waypoint mission typically
  uploads in a few seconds; a laggy moment stretches that, nothing more. If
  an upload genuinely fails after retries, check the relay console for a
  drone disconnect rather than blaming MP.

---

## 4. BENCH ACCEPTANCE CHECKLIST

Complete every item, in order, **before the first flight with the 4G kit
aboard**. All bench tests: **PROPS OFF**. No exceptions.

### 4.1 Link function (props off, battery powered, full RF chain)

- [ ] Drone dials into the relay; relay console shows connection + auth OK.
- [ ] MP connects to `127.0.0.1:5760`; full parameter download completes.
- [ ] Telemetry sane: attitude tracks when you tilt the frame; GPS position
      correct; battery voltage matches a multimeter.
- [ ] **Mode change** from MP (e.g. Stabilize -> AltHold -> Stabilize)
      succeeds and is confirmed in the HUD.
- [ ] **Parameter write** over 4G: change a harmless param (e.g. an SRx
      rate), verify it reads back, change it back.
- [ ] **Small mission upload** (3-5 waypoints) over the 4G path succeeds and
      reads back correctly (Read WPs).
- [ ] Web dashboard at `:8080` shows live attitude, position, battery, GPS,
      and STATUSTEXT messages concurrently with MP.

### 4.2 RF interference test (the one people skip and regret)

The LTE uplink (NTC Band 3, 1710-1785 MHz, up to ~2 W bursts) sits close to
GPS L1 and can also couple into compasses via the power wiring.

- [ ] With the modem **streaming continuously** (link up, MP connected),
      watch in MP for at least 10 minutes:
      - **Satellite count** on both GPS units -- should not drop vs.
        modem-off baseline.
      - **HDOP** -- should not degrade vs. baseline.
      - **Compass offsets / mag field** (Status tab, `magfield`) -- no jumps
        correlated with data bursts.
- [ ] Take the same measurements with the modem powered **off** and compare.
      More than 2-3 sats lost or a clear HDOP degradation means the antenna
      placement fails -- fix per [WIRING.md](WIRING.md) RF rules before flying.
- [ ] **Repeat the compass calibration with the modem TX active** (link up
      and streaming). The modem's supply current changes the local magnetic
      environment; a cal done with the modem off is a cal for an aircraft
      you are not flying.

### 4.3 Failsafe behavior test

- [ ] With the aircraft armed-on-bench disallowed (props off, ideally
      battery current-limited), MP connected over 4G and RC transmitter in
      hand: **kill the relay process** (Ctrl+C on the PC).
- [ ] Confirm on the FC side that **nothing happens**: no mode change, no
      RTL, no failsafe event in the messages -- because `FS_GCS_ENABLE=0`
      and RC is the control link.
- [ ] Restart the relay; confirm the ESP32 bridge reconnects on its own
      (watch its USB serial log or the relay console) and MP can reconnect.
- [ ] Separately verify the **RC failsafe** (Section 1.3): transmitter off
      -> throttle PWM drops below `FS_THR_VALUE` -> FC announces failsafe.

Only after all three sections pass is the aircraft cleared for a first
flight with the 4G kit -- and that first flight should still be
line-of-sight under RC, treating 4G as a passenger.
