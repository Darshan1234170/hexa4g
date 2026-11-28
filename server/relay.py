"""
HEXA4G relay server (single file).

Chain:
  ESP32+SIM7600 drone bridge --(TCP dial-out, port 5701)--> this relay
  Mission Planner (TCP client) --(port 5760)--> this relay
  Browser dashboard --(HTTP 8080, WebSocket /ws, JSON /api/state)--> this relay

Responsibilities:
  - Drone listener on :5701 with mandatory first-line auth ("HEXA4G-KEY <token>").
  - GCS listener on :5760 (multiple clients; downlink broadcast, uplink merge).
  - VERBATIM byte pipe drone <-> GCS. Nothing is ever injected on the GCS path.
  - Read-only pymavlink tee of the drone->ground stream feeding the dashboard.
  - 1 Hz keepalive HEARTBEAT toward the DRONE only (sysid 252) so the ESP32
    inbound-idle dead-link timer is fed and the carrier CGNAT mapping stays
    fresh even when Mission Planner is closed.
  - aiohttp: static www/ at /, WebSocket at /ws (5 Hz state + immediate
    STATUSTEXT events), JSON snapshot at /api/state.

Python 3.9 compatible (no match statements, no "X | Y" type unions).
Runs on the default Windows Proactor event loop via asyncio.run(main()).
"""

import os
import sys
import json
import math
import time
import socket
import asyncio
import datetime

# ---------------------------------------------------------------------------
# CONFIG
# ---------------------------------------------------------------------------
DRONE_PORT = 5701
GCS_PORT = 5760
HTTP_PORT = 8080
AUTH_TOKEN = "hexa4g"          # empty string disables auth enforcement
WWW_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "www")

AUTH_TIMEOUT_S = 3.0           # max wait for the auth line
AUTH_LINE_CAP = 128            # max bytes scanned for the auth line
READ_CHUNK = 4096              # socket read size
GCS_QUEUE_CHUNKS = 512         # per-GCS-client outbound queue depth (chunks)
DRONE_DRAIN_TIMEOUT_S = 5.0    # stalled-drone-uplink detector
STATE_BROADCAST_HZ = 5.0       # dashboard state rate
STATS_INTERVAL_S = 10.0        # console stats line period

# MAVLINK20 must be set BEFORE pymavlink is imported so the v2 wire protocol
# is available; the v20 dialect parser still accepts 0xFE (v1) frames too.
os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavdialect  # noqa: E402
from aiohttp import web, WSMsgType  # noqa: E402

# ArduCopter custom_mode -> human name (per spec, Copter numbering).
COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
}

MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4


def log(msg):
    """Timestamped console logging; flush so output is live under pythonw/redirects."""
    ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    print("[%s] %s" % (ts, msg), flush=True)


def fmt_addr(writer):
    peer = writer.get_extra_info("peername")
    if peer is None:
        return "unknown"
    try:
        return "%s:%d" % (peer[0], peer[1])
    except Exception:
        return str(peer)


def tune_socket(writer):
    """TCP_NODELAY on every socket + Windows keepalive ioctl (best effort)."""
    sock = writer.get_extra_info("socket")
    if sock is None:
        return
    try:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except (OSError, AttributeError):
        pass
    try:
        # (on, first-probe-after-ms, probe-interval-ms). Windows only; the
        # attribute does not exist elsewhere, hence the broad guard.
        sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 10000, 5000))
    except (OSError, AttributeError):
        pass


def safe_close(writer):
    try:
        writer.close()
    except Exception:
        pass


def gps_fix_str(fix_type):
    if fix_type <= 1:
        return "None"
    if fix_type == 2:
        return "2D"
    if fix_type == 3:
        return "3D"
    return "DGPS/RTK"


def clean_float(v, digits):
    """Round and reject non-finite values (NaN would produce invalid JSON)."""
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(f):
        return None
    return round(f, digits)


# ---------------------------------------------------------------------------
# Telemetry state extracted by the read-only tee
# ---------------------------------------------------------------------------
class Telemetry(object):

    def __init__(self):
        self.mode_name = None
        self.armed = False
        self.att = None            # {"roll","pitch","yaw"} degrees
        self.pos = None            # {"lat","lon","rel_alt","heading"}
        self.vfr = None            # {"groundspeed","alt","climb","throttle","heading"}
        self.bat = None            # {"voltage","current","remaining"}
        self.gps = [None, None]    # [GPS_RAW_INT, GPS2_RAW]
        self.last_hb_mono = None   # monotonic time of last autopilot heartbeat
        self.pkt_total = 0         # good MAVLink frames seen on the tee
        self.bad_total = 0         # MAVLink_bad_data / parser errors
        self.pkt_hz = 0.0
        self._rate_mark_t = time.monotonic()
        self._rate_mark_n = 0

    def on_drone_connect(self):
        # Heartbeat age restarts for the new link. Last-known telemetry values
        # are intentionally kept so the dashboard shows the last position etc.
        self.last_hb_mono = None

    def update_rate(self):
        """Recompute pkt_hz over a >=1 s sliding window; cheap, called at 5 Hz."""
        now = time.monotonic()
        dt = now - self._rate_mark_t
        if dt >= 1.0:
            self.pkt_hz = (self.pkt_total - self._rate_mark_n) / dt
            self._rate_mark_t = now
            self._rate_mark_n = self.pkt_total

    def update_from_msg(self, m):
        """Apply one parsed MAVLink message. Returns a statustext event dict
        that must be pushed to WebSocket clients immediately, else None."""
        t = m.get_type()

        if t == "HEARTBEAT":
            # Ignore GCS-type heartbeats (e.g. another ground station's
            # traffic reflected downstream) -- they are not the autopilot.
            if m.type == MAV_TYPE_GCS:
                return None
            self.last_hb_mono = time.monotonic()
            self.mode_name = COPTER_MODES.get(m.custom_mode,
                                              "MODE(%d)" % m.custom_mode)
            self.armed = bool(m.base_mode & 0x80)

        elif t == "GLOBAL_POSITION_INT":
            heading = None if m.hdg == 65535 else m.hdg / 100.0
            self.pos = {
                "lat": clean_float(m.lat / 1.0e7, 7),
                "lon": clean_float(m.lon / 1.0e7, 7),
                "rel_alt": clean_float(m.relative_alt / 1000.0, 2),  # mm -> m
                "heading": clean_float(heading, 1) if heading is not None else None,
            }

        elif t == "ATTITUDE":
            self.att = {
                "roll": clean_float(math.degrees(m.roll), 2),
                "pitch": clean_float(math.degrees(m.pitch), 2),
                "yaw": clean_float(math.degrees(m.yaw), 2),
            }

        elif t == "VFR_HUD":
            self.vfr = {
                "groundspeed": clean_float(m.groundspeed, 2),
                "alt": clean_float(m.alt, 2),
                "climb": clean_float(m.climb, 2),
                "throttle": int(m.throttle),
                "heading": int(m.heading),
            }

        elif t == "SYS_STATUS":
            # voltage_battery: mV, 65535 = not measured.
            # current_battery: 10 mA units, -1 = no sensor.
            # battery_remaining: %, -1 = not estimated.
            volt = None if m.voltage_battery == 65535 else m.voltage_battery / 1000.0
            curr = None if m.current_battery == -1 else m.current_battery / 100.0
            rem = None if m.battery_remaining == -1 else int(m.battery_remaining)
            self.bat = {
                "voltage": clean_float(volt, 2) if volt is not None else None,
                "current": clean_float(curr, 2) if curr is not None else None,
                "remaining": rem,
            }

        elif t == "GPS_RAW_INT" or t == "GPS2_RAW":
            idx = 0 if t == "GPS_RAW_INT" else 1
            hdop = None if m.eph == 65535 else m.eph / 100.0
            self.gps[idx] = {
                "fix": int(m.fix_type),
                "fix_str": gps_fix_str(m.fix_type),
                "sats": int(m.satellites_visible),
                "hdop": clean_float(hdop, 2) if hdop is not None else None,
            }

        elif t == "STATUSTEXT":
            text = m.text
            if isinstance(text, bytes):
                text = text.decode("ascii", "replace")
            text = text.rstrip("\x00")
            return {
                "type": "statustext",
                "severity": int(m.severity),
                "text": text,
                "ts": time.time(),
            }

        return None


# ---------------------------------------------------------------------------
# GCS client bookkeeping
# ---------------------------------------------------------------------------
class GcsClient(object):
    _next_id = 1

    def __init__(self, writer, addr):
        self.writer = writer
        self.addr = addr
        # Bounded per-client queue: a stalled Mission Planner instance drops
        # its own chunks instead of stalling the drone read loop or peers.
        self.queue = asyncio.Queue(maxsize=GCS_QUEUE_CHUNKS)
        self.drops = 0
        self.id = GcsClient._next_id
        GcsClient._next_id += 1


# ---------------------------------------------------------------------------
# Relay
# ---------------------------------------------------------------------------
class Relay(object):

    def __init__(self):
        self.telemetry = Telemetry()

        self.drone_writer = None       # StreamWriter of the active drone link
        self.drone_addr = None
        self.drone_gen = 0             # generation counter: cleanup guard when
                                       # a new drone connection replaces an old one
        self.parser = None             # fresh per drone connection

        self.gcs_clients = set()       # set of GcsClient
        self.ws_clients = set()        # set of WebSocketResponse

        self.bytes_down = 0            # drone -> ground (counted once at ingest)
        self.bytes_up = 0              # ground -> drone (GCS uplink actually sent)
        self.drone_conn_count = 0

        # Dedicated MAVLink instance for the keepalive heartbeat so it has its
        # own seq numbers and identity: sysid 252 / comp 190, never the FC's GCS.
        self.hb_mav = mavdialect.MAVLink(None, srcSystem=252, srcComponent=190)

    # -- state snapshot ------------------------------------------------------

    def build_state(self):
        tm = self.telemetry
        tm.update_rate()
        hb_age = None
        if tm.last_hb_mono is not None:
            hb_age = round(time.monotonic() - tm.last_hb_mono, 2)
        return {
            "type": "state",
            "link": {
                "drone": self.drone_writer is not None,
                "hb_age_s": hb_age,
                "pkt_hz": round(tm.pkt_hz, 1),
                "bad": tm.bad_total,
                "mp_clients": len(self.gcs_clients),
                "bytes_down": self.bytes_down,
                "bytes_up": self.bytes_up,
                "drone_addr": self.drone_addr,
            },
            "mode": {"name": tm.mode_name, "armed": tm.armed},
            "att": tm.att,
            "pos": tm.pos,
            "vfr": tm.vfr,
            "bat": tm.bat,
            "gps": [tm.gps[0], tm.gps[1]],
        }

    # -- drone side ----------------------------------------------------------

    async def _read_auth_line(self, reader):
        """Consume the mandatory first line before any MAVLink bytes.

        Returns (line_bytes_or_None, leftover_bytes, eof_bool).
        line is None when no newline arrived within AUTH_TIMEOUT_S or within
        the AUTH_LINE_CAP; leftover is whatever was buffered past the newline
        (or everything buffered if no line was found)."""
        buf = b""
        deadline = time.monotonic() + AUTH_TIMEOUT_S
        while b"\n" not in buf and len(buf) < AUTH_LINE_CAP:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None, buf, False
            try:
                chunk = await asyncio.wait_for(
                    reader.read(AUTH_LINE_CAP - len(buf)), timeout=remaining)
            except asyncio.TimeoutError:
                return None, buf, False
            if not chunk:
                return None, buf, True
            buf += chunk
        if b"\n" in buf:
            line, _sep, leftover = buf.partition(b"\n")
            return line, leftover, False
        return None, buf, False  # cap hit without a newline

    async def handle_drone(self, reader, writer):
        addr = fmt_addr(writer)
        tune_socket(writer)
        log("DRONE: connection from %s" % addr)

        my_gen = 0
        authed = False
        try:
            line, leftover, eof = await self._read_auth_line(reader)

            if line is not None:
                text = line.decode("ascii", "replace").strip()
                if AUTH_TOKEN == "" or text == ("HEXA4G-KEY " + AUTH_TOKEN):
                    authed = True
                    log("DRONE: auth OK from %s" % addr)
                else:
                    log("DRONE: auth FAILED from %s (bad token line) -- closing" % addr)
            else:
                # No line arrived (timeout / 128 B cap / EOF). With auth
                # enforced that is a failure; with auth disabled the buffered
                # bytes are treated as ordinary data.
                if AUTH_TOKEN == "":
                    authed = True
                    log("DRONE: no auth line from %s (auth disabled, "
                        "buffered %d B treated as data)" % (addr, len(leftover)))
                else:
                    log("DRONE: auth FAILED from %s (no auth line within "
                        "%.0f s / %d B) -- closing" % (addr, AUTH_TIMEOUT_S, AUTH_LINE_CAP))

            if not authed or (eof and not leftover):
                if eof and authed:
                    log("DRONE: %s closed immediately after connect" % addr)
                safe_close(writer)
                return

            # Single active drone rule: the new connection replaces the old.
            old_writer = self.drone_writer
            if old_writer is not None:
                log("DRONE: new connection replaces previous drone link (%s)"
                    % self.drone_addr)
                safe_close(old_writer)

            self.drone_gen += 1
            my_gen = self.drone_gen
            self.drone_conn_count += 1
            self.drone_writer = writer
            self.drone_addr = addr
            # Fresh parser on every drone connection prevents mid-frame desync
            # from a torn previous stream corrupting the new one.
            self.parser = mavdialect.MAVLink(None)
            self.parser.robust_parsing = True
            self.telemetry.on_drone_connect()

            if leftover:
                self._process_downlink(leftover)
            if eof:
                return

            while True:
                data = await reader.read(READ_CHUNK)
                if not data:
                    break
                self._process_downlink(data)

        except (ConnectionError, OSError, asyncio.IncompleteReadError) as exc:
            log("DRONE: link error on %s: %r" % (addr, exc))
        finally:
            safe_close(writer)
            if my_gen != 0:
                if self.drone_gen == my_gen:
                    # Still the active connection: clear the slot.
                    self.drone_writer = None
                    self.drone_addr = None
                    log("DRONE: %s disconnected" % addr)
                else:
                    # A newer connection already took over; do not touch state.
                    log("DRONE: superseded connection %s closed" % addr)

    def _process_downlink(self, data):
        """Drone -> ground bytes: broadcast verbatim to every GCS client and
        feed the read-only telemetry tee. Never blocks the drone read loop."""
        self.bytes_down += len(data)

        # 1) Verbatim broadcast (queues; slow clients drop their own chunks).
        for client in list(self.gcs_clients):
            try:
                client.queue.put_nowait(data)
            except asyncio.QueueFull:
                client.drops += 1
                if client.drops == 1 or client.drops % 500 == 0:
                    log("GCS: client %d (%s) slow -- dropped %d downlink chunks"
                        % (client.id, client.addr, client.drops))

        # 2) Read-only tee. Parser trouble must never break the byte pipe.
        parser = self.parser
        if parser is None:
            return
        try:
            msgs = parser.parse_buffer(data)
        except Exception:
            self.telemetry.bad_total += 1
            msgs = None
        if not msgs:
            return
        for m in msgs:
            if isinstance(m, mavdialect.MAVLink_bad_data):
                self.telemetry.bad_total += 1
                continue
            self.telemetry.pkt_total += 1
            try:
                event = self.telemetry.update_from_msg(m)
            except Exception as exc:
                log("TEE: message handling error: %r" % exc)
                continue
            if event is not None:
                # STATUSTEXT pushes immediately; run as a task so a slow
                # WebSocket never stalls the drone pipe.
                asyncio.get_event_loop().create_task(
                    self._ws_send_all(json.dumps(event)))

    async def _send_to_drone(self, data, origin):
        """Uplink toward the drone with a stall guard. Returns True on success."""
        w = self.drone_writer
        if w is None:
            return False
        try:
            w.write(data)
            await asyncio.wait_for(w.drain(), timeout=DRONE_DRAIN_TIMEOUT_S)
            return True
        except asyncio.TimeoutError:
            log("DRONE: uplink drain timeout (%s) -- closing stalled drone link"
                % origin)
            safe_close(w)
            return False
        except (ConnectionError, OSError) as exc:
            log("DRONE: uplink write failed (%s): %r" % (origin, exc))
            safe_close(w)
            return False

    # -- GCS side ------------------------------------------------------------

    async def handle_gcs(self, reader, writer):
        addr = fmt_addr(writer)
        tune_socket(writer)
        client = GcsClient(writer, addr)
        self.gcs_clients.add(client)
        log("GCS: client %d connected from %s (%d total)"
            % (client.id, addr, len(self.gcs_clients)))

        sender = asyncio.get_event_loop().create_task(self._gcs_sender(client))
        try:
            while True:
                data = await reader.read(READ_CHUNK)
                if not data:
                    break
                # Uplink from any GCS client is forwarded verbatim; if no
                # drone is connected the bytes are dropped (MP will retry).
                if await self._send_to_drone(data, "gcs %d" % client.id):
                    self.bytes_up += len(data)
        except (ConnectionError, OSError) as exc:
            log("GCS: client %d link error: %r" % (client.id, exc))
        finally:
            self.gcs_clients.discard(client)
            sender.cancel()
            try:
                await asyncio.gather(sender, return_exceptions=True)
            except Exception:
                pass
            safe_close(writer)
            log("GCS: client %d (%s) disconnected (%d total)"
                % (client.id, addr, len(self.gcs_clients)))

    async def _gcs_sender(self, client):
        """Drains the per-client queue to the client socket."""
        try:
            while True:
                data = await client.queue.get()
                if data is None:
                    break
                client.writer.write(data)
                await client.writer.drain()
        except asyncio.CancelledError:
            raise
        except (ConnectionError, OSError):
            # Read side of handle_gcs will notice and clean up.
            safe_close(client.writer)

    # -- periodic tasks ------------------------------------------------------

    async def keepalive_task(self):
        """1 Hz HEARTBEAT toward the DRONE only (never toward GCS clients).
        Feeds the ESP32 inbound-idle dead-link timer and keeps the carrier
        CGNAT mapping alive when Mission Planner is closed."""
        while True:
            try:
                await asyncio.sleep(1.0)
                if self.drone_writer is None:
                    continue
                msg = self.hb_mav.heartbeat_encode(
                    MAV_TYPE_GCS,            # type=6
                    MAV_AUTOPILOT_INVALID,   # autopilot=8
                    0,                       # base_mode
                    0,                       # custom_mode
                    MAV_STATE_ACTIVE)        # system_status
                data = msg.pack(self.hb_mav)
                await self._send_to_drone(data, "keepalive")
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                log("KEEPALIVE: error: %r" % exc)

    async def state_broadcast_task(self):
        """5 Hz JSON state snapshot to all WebSocket dashboard clients."""
        interval = 1.0 / STATE_BROADCAST_HZ
        while True:
            try:
                await asyncio.sleep(interval)
                if self.ws_clients:
                    await self._ws_send_all(json.dumps(self.build_state()))
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                log("WSCAST: error: %r" % exc)

    async def stats_task(self):
        while True:
            try:
                await asyncio.sleep(STATS_INTERVAL_S)
                tm = self.telemetry
                tm.update_rate()
                drone = "up (%s)" % self.drone_addr if self.drone_writer else "down"
                log("STATS: drone=%s pkt=%.1f/s bad=%d down=%dB up=%dB "
                    "gcs=%d ws=%d drone_conns=%d"
                    % (drone, tm.pkt_hz, tm.bad_total, self.bytes_down,
                       self.bytes_up, len(self.gcs_clients),
                       len(self.ws_clients), self.drone_conn_count))
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                log("STATS: error: %r" % exc)

    async def _ws_send_all(self, payload):
        for ws in list(self.ws_clients):
            try:
                await ws.send_str(payload)
            except Exception:
                self.ws_clients.discard(ws)

    # -- HTTP / WebSocket ----------------------------------------------------

    async def http_index(self, request):
        path = os.path.join(WWW_DIR, "index.html")
        if os.path.isfile(path):
            return web.FileResponse(path)
        return web.Response(
            text="HEXA4G relay is running.\n"
                 "Dashboard files not found (expected server/www/index.html).\n",
            content_type="text/plain")

    async def http_state(self, request):
        return web.json_response(self.build_state())

    async def http_ws(self, request):
        ws = web.WebSocketResponse(heartbeat=30.0)
        await ws.prepare(request)
        self.ws_clients.add(ws)
        log("WS: dashboard client connected (%d total)" % len(self.ws_clients))
        try:
            # Immediate snapshot so the page paints before the next 5 Hz tick.
            await ws.send_str(json.dumps(self.build_state()))
            async for msg in ws:
                # Dashboard is strictly read-only: all inbound frames are
                # ignored; nothing a browser sends can reach the drone.
                if msg.type == WSMsgType.ERROR:
                    break
        finally:
            self.ws_clients.discard(ws)
            log("WS: dashboard client disconnected (%d total)"
                % len(self.ws_clients))
        return ws

    # -- wrappers so one bad connection can never kill a listener ------------

    async def _drone_conn(self, reader, writer):
        try:
            await self.handle_drone(reader, writer)
        except Exception as exc:
            log("DRONE: handler crashed: %r" % exc)
            safe_close(writer)

    async def _gcs_conn(self, reader, writer):
        try:
            await self.handle_gcs(reader, writer)
        except Exception as exc:
            log("GCS: handler crashed: %r" % exc)
            safe_close(writer)

    # -- lifecycle -----------------------------------------------------------

    async def run(self):
        # add_static raises if the directory is missing; create it so the
        # relay still starts before the dashboard files are installed.
        if not os.path.isdir(WWW_DIR):
            os.makedirs(WWW_DIR, exist_ok=True)

        drone_server = await asyncio.start_server(
            self._drone_conn, "0.0.0.0", DRONE_PORT)
        gcs_server = await asyncio.start_server(
            self._gcs_conn, "0.0.0.0", GCS_PORT)

        app = web.Application()
        # Order matters: explicit routes must be registered before the
        # catch-all static prefix.
        app.router.add_get("/ws", self.http_ws)
        app.router.add_get("/api/state", self.http_state)
        app.router.add_get("/", self.http_index)
        app.router.add_static("/", WWW_DIR)
        runner = web.AppRunner(app, access_log=None)
        await runner.setup()
        site = web.TCPSite(runner, "0.0.0.0", HTTP_PORT)
        await site.start()

        log("HEXA4G relay started")
        log("  drone listener : 0.0.0.0:%d (auth %s)"
            % (DRONE_PORT, "ENABLED" if AUTH_TOKEN else "DISABLED"))
        log("  GCS listener   : 0.0.0.0:%d "
            "(Mission Planner: TCP client to 127.0.0.1:%d)"
            % (GCS_PORT, GCS_PORT))
        log("  dashboard      : http://127.0.0.1:%d/  (ws /ws, json /api/state)"
            % HTTP_PORT)

        tasks = [
            asyncio.get_event_loop().create_task(self.keepalive_task()),
            asyncio.get_event_loop().create_task(self.state_broadcast_task()),
            asyncio.get_event_loop().create_task(self.stats_task()),
        ]
        try:
            # Periodic tasks never return; this keeps the process alive while
            # the two stream servers and the aiohttp site serve in background.
            await asyncio.gather(*tasks)
        finally:
            for t in tasks:
                t.cancel()
            drone_server.close()
            gcs_server.close()
            try:
                await runner.cleanup()
            except Exception:
                pass


async def main():
    relay = Relay()
    await relay.run()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        log("Relay stopped by user (Ctrl+C)")
        sys.exit(0)
