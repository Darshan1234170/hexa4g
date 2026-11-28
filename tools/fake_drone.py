#!/usr/bin/env python3
"""fake_drone.py -- HEXA4G test tool (builder B7).

Emulates the DRONE side of the HEXA4G link (ESP32 bridge + Pixhawk) so the
relay server and dashboard can be exercised end to end with no hardware.

Behavior (mirrors the real bridge contract):
  * TCP CLIENT: dials OUT to the relay drone port (--host/--port,
    default 127.0.0.1:5701), exactly like the SIM7600 does.
  * Sends the single ASCII auth line "HEXA4G-KEY <token>\\n" BEFORE any
    MAVLink bytes (relay auth contract; default token "hexa4g").
  * Streams MAVLink telemetry as srcSystem=1 srcComponent=1 using the
    pymavlink dialects.v20 ardupilotmega encoder. MAVLink2 (0xFD) frames
    by default; pass --mav1 to force MAVLink1 (0xFE) framing, matching a
    Pixhawk on SERIAL2_PROTOCOL=1.
  * Parses every inbound byte and prints each received MAVLink message
    name + source sysid/compid -- this proves the uplink path. With only
    the relay running you should see its 1 Hz keepalive HEARTBEAT from
    sysid 252; with Mission Planner attached you will also see its
    HEARTBEAT/REQUEST_DATA_STREAM/PARAM_REQUEST_LIST traffic.

Simulated streams:
  HEARTBEAT            1 Hz   type 13 hexarotor, ArduPilotMega, armed, LOITER
  SYS_STATUS           1 Hz   battery draining from 25200 mV, 12.0 A
  GPS_RAW_INT          1 Hz   3D fix, 14 sats, eph 80
  GPS2_RAW             1 Hz   3D fix, 12 sats, eph 90
  ATTITUDE            10 Hz   gentle sine roll/pitch, yaw follows track
  GLOBAL_POSITION_INT  5 Hz   slow circle around 27.7172 N 85.3240 E,
                              relative alt climbing to 50 m
  VFR_HUD              4 Hz   groundspeed ~4 m/s, throttle 45 pct
  STATUSTEXT           every 15 s, cycling severities

Auto-reconnects 2 s after a dropped link (use --once to exit instead).
Clean Ctrl-C. Python 3.9 compatible. stdlib + pymavlink only. ASCII only.
"""

import argparse
import math
import os
import select
import socket
import sys
import time

# Must be set before any pymavlink import so the MAVLink2 wire format is
# enabled (same rule the relay follows).
os.environ.setdefault("MAVLINK20", "1")

from pymavlink.dialects.v20 import ardupilotmega as mavdialect

# ---------------------------------------------------------------------------
# Simulation constants
# ---------------------------------------------------------------------------
CENTER_LAT = 27.7172       # deg, matches the dashboard default map center
CENTER_LON = 85.3240       # deg
HOME_ALT_M = 1300.0        # AMSL meters (Kathmandu valley-ish)
RADIUS_M = 80.0            # orbit radius, meters
ANG_RATE = 0.05            # rad/s -> full circle ~126 s, tangential ~4 m/s
CLIMB_RATE = 0.5           # m/s climb until MAX_REL_ALT
MAX_REL_ALT = 50.0         # meters
M_PER_DEG_LAT = 111320.0   # meters per degree of latitude

# HEARTBEAT constants
MAV_TYPE_HEXAROTOR = 13
MAV_AUTOPILOT_ARDUPILOTMEGA = 3
BASE_MODE = 0x80 | 0x01    # SAFETY_ARMED | CUSTOM_MODE_ENABLED
CUSTOM_MODE_LOITER = 5
MAV_STATE_ACTIVE = 4

# SYS_STATUS sensor bitmask: gyro|accel|mag|abs_pressure|gps
SENSOR_MASK = 0x0000002F

# STATUSTEXT rotation: (severity, text). Severities cycle so the dashboard
# msg-log color coding (0-3 critical, 4-5 warn, 6-7 muted) can be verified.
STATUSTEXTS = [
    (6, "HEXA4G sim: telemetry link nominal"),
    (4, "HEXA4G sim: simulated battery warning"),
    (2, "HEXA4G sim: simulated critical event"),
    (5, "HEXA4G sim: simulated notice message"),
    (0, "HEXA4G sim: simulated emergency event"),
    (7, "HEXA4G sim: simulated debug message"),
]


def log(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg))
    sys.stdout.flush()


class SocketWriter(object):
    """File-like adapter so the pymavlink MAVLink encoder writes straight to
    the TCP socket. Using MAVLink.<msg>_send() (instead of manual pack)
    keeps the outgoing sequence counter correct automatically."""

    def __init__(self, sock):
        self.sock = sock
        self.tx_bytes = 0

    def write(self, data):
        self.sock.sendall(data)
        self.tx_bytes += len(data)


def sim_state(t):
    """Kinematic state of the simulated hexacopter at mission time t (s).

    The vehicle flies a slow anticlockwise-parameterized circle of
    RADIUS_M around CENTER while climbing to MAX_REL_ALT.
    """
    theta = ANG_RATE * t
    lat = CENTER_LAT + (RADIUS_M * math.cos(theta)) / M_PER_DEG_LAT
    lon = CENTER_LON + (RADIUS_M * math.sin(theta)) / (
        M_PER_DEG_LAT * math.cos(math.radians(CENTER_LAT)))
    # Tangential velocity in NED north/east components (m/s): derivative of
    # the position parameterization above.
    vn = -RADIUS_M * ANG_RATE * math.sin(theta)
    ve = RADIUS_M * ANG_RATE * math.cos(theta)
    speed = RADIUS_M * ANG_RATE
    heading = (math.degrees(math.atan2(ve, vn)) + 360.0) % 360.0
    rel_alt = min(MAX_REL_ALT, CLIMB_RATE * t)
    climb = CLIMB_RATE if rel_alt < MAX_REL_ALT else 0.0
    return {
        "lat": lat, "lon": lon, "vn": vn, "ve": ve, "speed": speed,
        "heading": heading, "rel_alt": rel_alt, "climb": climb,
    }


class Session(object):
    """One connected TCP session: schedules TX streams, drains/parses RX."""

    def __init__(self, sock, force_mavlink1):
        self.sock = sock
        self.writer = SocketWriter(sock)
        self.mav = mavdialect.MAVLink(self.writer, srcSystem=1, srcComponent=1)
        # Separate parser instance for the inbound (uplink) direction.
        self.rx = mavdialect.MAVLink(None)
        self.rx.robust_parsing = True
        self.force1 = force_mavlink1
        self.t0 = time.monotonic()
        self.rx_bytes = 0
        self.rx_msgs = 0
        self.rx_bad = 0
        self.statustext_idx = 0

    # ----- TX stream callbacks (t = seconds since session start) -----

    def send_heartbeat(self, t):
        self.mav.heartbeat_send(
            MAV_TYPE_HEXAROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
            BASE_MODE, CUSTOM_MODE_LOITER, MAV_STATE_ACTIVE,
            force_mavlink1=self.force1)

    def send_sys_status(self, t):
        # Battery drains slowly: 5 mV/s from 25200 mV, floor 19800 mV;
        # remaining drops ~1 pct per 18 s, floor 5 pct.
        voltage = 25200 - int(t * 5.0)
        if voltage < 19800:
            voltage = 19800
        remaining = 100 - int(t / 18.0)
        if remaining < 5:
            remaining = 5
        self.mav.sys_status_send(
            SENSOR_MASK, SENSOR_MASK, SENSOR_MASK,
            250,            # load: 25.0 pct in 0.1 pct units
            voltage,        # mV
            1200,           # current in 10 mA units = 12.0 A
            remaining,      # pct
            0, 0, 0, 0, 0, 0,
            force_mavlink1=self.force1)

    def send_gps(self, t):
        s = sim_state(t)
        usec = int(t * 1e6)
        lat7 = int(round(s["lat"] * 1e7))
        lon7 = int(round(s["lon"] * 1e7))
        alt_mm = int(round((HOME_ALT_M + s["rel_alt"]) * 1000.0))
        vel = int(round(s["speed"] * 100.0))          # cm/s
        cog = int(round(s["heading"] * 100.0)) % 36000  # cdeg
        self.mav.gps_raw_int_send(
            usec, 3, lat7, lon7, alt_mm, 80, 120, vel, cog, 14,
            force_mavlink1=self.force1)
        self.mav.gps2_raw_send(
            usec, 3, lat7, lon7, alt_mm, 90, 130, vel, cog, 12, 0, 0,
            force_mavlink1=self.force1)

    def send_attitude(self, t):
        s = sim_state(t)
        roll = 0.12 * math.sin(0.5 * t)               # +/- ~7 deg
        pitch = 0.08 * math.sin(0.3 * t)              # +/- ~4.6 deg
        yaw = math.radians(s["heading"])              # follow the track
        if yaw > math.pi:
            yaw -= 2.0 * math.pi
        self.mav.attitude_send(
            int(t * 1000.0) & 0xFFFFFFFF,
            roll, pitch, yaw,
            0.06 * math.cos(0.5 * t),                 # d(roll)/dt
            0.024 * math.cos(0.3 * t),                # d(pitch)/dt
            ANG_RATE,                                 # yaw rate
            force_mavlink1=self.force1)

    def send_global_position(self, t):
        s = sim_state(t)
        self.mav.global_position_int_send(
            int(t * 1000.0) & 0xFFFFFFFF,
            int(round(s["lat"] * 1e7)),               # degE7
            int(round(s["lon"] * 1e7)),               # degE7
            int(round((HOME_ALT_M + s["rel_alt"]) * 1000.0)),  # AMSL mm
            int(round(s["rel_alt"] * 1000.0)),        # relative alt mm
            int(round(s["vn"] * 100.0)),              # cm/s north
            int(round(s["ve"] * 100.0)),              # cm/s east
            int(round(-s["climb"] * 100.0)),          # cm/s down (NED)
            int(round(s["heading"] * 100.0)) % 36000,  # cdeg
            force_mavlink1=self.force1)

    def send_vfr_hud(self, t):
        s = sim_state(t)
        self.mav.vfr_hud_send(
            s["speed"],                               # airspeed m/s
            s["speed"],                               # groundspeed m/s
            int(round(s["heading"])) % 360,           # heading deg
            45,                                       # throttle pct
            HOME_ALT_M + s["rel_alt"],                # alt AMSL m
            s["climb"],                               # climb m/s
            force_mavlink1=self.force1)

    def send_statustext(self, t):
        sev, text = STATUSTEXTS[self.statustext_idx % len(STATUSTEXTS)]
        self.statustext_idx += 1
        self.mav.statustext_send(sev, text.encode("ascii"),
                                 force_mavlink1=self.force1)
        log("TX STATUSTEXT sev=%d '%s'" % (sev, text))

    # ----- RX handling -----

    def handle_rx(self, chunk):
        self.rx_bytes += len(chunk)
        msgs = self.rx.parse_buffer(chunk)
        if not msgs:
            return
        for m in msgs:
            if m.get_type() == "BAD_DATA":
                self.rx_bad += 1
                continue
            self.rx_msgs += 1
            # Proof of a working uplink: relay keepalive HEARTBEAT is
            # sys=252 comp=190; Mission Planner is usually sys=255.
            log("RX %-24s from sys=%d comp=%d"
                % (m.get_type(), m.get_srcSystem(), m.get_srcComponent()))

    # ----- Main loop -----

    def run(self):
        # [period_s, next_due_monotonic, callback]
        now = time.monotonic()
        streams = [
            [1.00, now, self.send_heartbeat],
            [1.00, now, self.send_sys_status],
            [1.00, now, self.send_gps],
            [0.10, now, self.send_attitude],
            [0.20, now, self.send_global_position],
            [0.25, now, self.send_vfr_hud],
            [15.0, now, self.send_statustext],
        ]
        last_stats = now
        while True:
            now = time.monotonic()
            t = now - self.t0
            for st in streams:
                if now >= st[1]:
                    st[2](t)
                    st[1] += st[0]
                    if st[1] < now:  # fell behind (stall) -> resync
                        st[1] = now + st[0]
            if now - last_stats >= 10.0:
                last_stats = now
                log("stats: tx=%d B, rx=%d B, rx_msgs=%d, rx_bad=%d"
                    % (self.writer.tx_bytes, self.rx_bytes,
                       self.rx_msgs, self.rx_bad))
            # Sleep until the next stream is due, but wake early for RX.
            next_due = streams[0][1]
            for st in streams:
                if st[1] < next_due:
                    next_due = st[1]
            timeout = next_due - time.monotonic()
            if timeout < 0.0:
                timeout = 0.0
            elif timeout > 0.05:
                timeout = 0.05
            readable, _, _ = select.select([self.sock], [], [], timeout)
            if readable:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise ConnectionError("relay closed the connection")
                self.handle_rx(chunk)


def main():
    ap = argparse.ArgumentParser(
        description="HEXA4G fake drone: dials the relay drone port and "
                    "streams simulated hexacopter MAVLink telemetry.")
    ap.add_argument("--host", default="127.0.0.1",
                    help="relay host to dial (default 127.0.0.1)")
    ap.add_argument("--port", type=int, default=5701,
                    help="relay drone port (default 5701)")
    ap.add_argument("--token", default="hexa4g",
                    help="auth token for the HEXA4G-KEY line (default hexa4g)")
    ap.add_argument("--mav1", action="store_true",
                    help="force MAVLink1 (0xFE) framing instead of MAVLink2")
    ap.add_argument("--once", action="store_true",
                    help="exit on disconnect instead of redialing")
    args = ap.parse_args()

    while True:
        sock = None
        try:
            log("dialing relay %s:%d ..." % (args.host, args.port))
            sock = socket.create_connection((args.host, args.port), timeout=10)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # Auth preamble: one ASCII line before any MAVLink bytes.
            sock.sendall(("HEXA4G-KEY %s\n" % args.token).encode("ascii"))
            log("connected, auth line sent (token '%s'), streaming %s"
                % (args.token, "MAVLink1" if args.mav1 else "MAVLink2"))
            Session(sock, args.mav1).run()
        except KeyboardInterrupt:
            log("interrupted, exiting")
            return
        except OSError as exc:
            log("link error: %s" % exc)
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        if args.once:
            return
        log("reconnecting in 2 s (Ctrl-C to quit)")
        try:
            time.sleep(2.0)
        except KeyboardInterrupt:
            log("interrupted, exiting")
            return


if __name__ == "__main__":
    main()
