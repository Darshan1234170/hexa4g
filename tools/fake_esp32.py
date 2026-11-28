#!/usr/bin/env python3
"""fake_esp32.py -- HEXA4G test tool (builder B7).

Emulates the ESP32+SIM7600 bridge role for SITL-in-the-loop testing.
The real bridge sits between the Pixhawk UART and a transparent-TCP modem
socket; this tool sits between an ArduPilot SITL TCP port and the relay:

    SITL (TCP server, default 127.0.0.1:5760)
        ^
        | dial OUT                    dial OUT
        +---------- fake_esp32.py ----------> relay drone port
                                              (default 127.0.0.1:5701)

  * Dials OUT to BOTH ends (just like the real bridge dials out through
    the carrier -- nothing ever listens on the drone side).
  * Sends the auth line "HEXA4G-KEY <token>\\n" to the RELAY side only,
    BEFORE piping any bytes (relay auth contract).
  * Then pipes raw bytes verbatim in both directions (two threads) and
    logs cumulative + per-interval byte counts every 5 s.
  * If either end drops, both sockets are closed and both ends are
    redialed after 2 s (use --once to exit instead). Clean Ctrl-C.

NOTE: ArduPilot SITL listens on TCP 5760 by default, which collides with
the relay GCS port if everything runs on one PC. Run SITL on another port
(e.g. sim_vehicle.py ... --out=tcpin:0.0.0.0:5763) or on another machine,
then point --sitl at it.

Python 3.9 compatible. stdlib only. ASCII only.
"""

import argparse
import socket
import sys
import threading
import time

STATS_INTERVAL_S = 5.0
RECV_CHUNK = 4096
RECONNECT_DELAY_S = 2.0


def log(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg))
    sys.stdout.flush()


def parse_hostport(text, default_port):
    """Parse 'host:port' (or bare 'host') into (host, port)."""
    if ":" in text:
        host, _, port_s = text.rpartition(":")
        try:
            return host, int(port_s)
        except ValueError:
            raise SystemExit("bad host:port value: %r" % text)
    return text, default_port


class Pump(threading.Thread):
    """Moves bytes src -> dst until either socket dies, then flags stop.

    self.total is only ever written by this thread and only read by the
    stats loop, so no lock is needed.
    """

    def __init__(self, label, src, dst, stop_event):
        threading.Thread.__init__(self, name=label)
        self.daemon = True
        self.label = label
        self.src = src
        self.dst = dst
        self.stop_event = stop_event
        self.total = 0

    def run(self):
        try:
            while not self.stop_event.is_set():
                try:
                    data = self.src.recv(RECV_CHUNK)
                except socket.timeout:
                    continue  # 1 s recv timeout: recheck stop flag
                except OSError:
                    break
                if not data:
                    log("%s: peer closed the connection" % self.label)
                    break
                try:
                    self.dst.sendall(data)
                except OSError:
                    break
                self.total += len(data)
        finally:
            # Any pump death takes the whole session down (the real bridge
            # would reconnect the modem leg the same way).
            self.stop_event.set()


def dial(what, host, port):
    log("dialing %s at %s:%d ..." % (what, host, port))
    sock = socket.create_connection((host, port), timeout=10)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(1.0)  # short recv timeout so pumps can notice shutdown
    log("%s connected" % what)
    return sock


def run_session(args):
    sitl_host, sitl_port = parse_hostport(args.sitl, 5760)
    relay_host, relay_port = parse_hostport(args.relay, 5701)

    sitl = dial("SITL", sitl_host, sitl_port)
    try:
        relay = dial("relay", relay_host, relay_port)
    except OSError:
        sitl.close()
        raise

    down = None
    up = None
    try:
        # Auth line to the RELAY side only, before any piped bytes.
        relay.sendall(("HEXA4G-KEY %s\n" % args.token).encode("ascii"))
        log("auth line sent to relay (token '%s'), piping bytes" % args.token)

        stop = threading.Event()
        down = Pump("down (sitl->relay)", sitl, relay, stop)
        up = Pump("up (relay->sitl)", relay, sitl, stop)
        down.start()
        up.start()

        last_down = 0
        last_up = 0
        t_last = time.monotonic()
        # Event.wait returns True when stop is set -> loop exits without a
        # final (partial-interval) stats line.
        while not stop.wait(STATS_INTERVAL_S):
            now = time.monotonic()
            dt = now - t_last
            if dt <= 0.0:
                dt = STATS_INTERVAL_S
            d = down.total
            u = up.total
            log("stats: down(sitl->relay) %d B total (%.1f B/s) | "
                "up(relay->sitl) %d B total (%.1f B/s)"
                % (d, (d - last_down) / dt, u, (u - last_up) / dt))
            last_down = d
            last_up = u
            t_last = now
    finally:
        # Tear down both legs so both pump threads unblock promptly.
        for sock in (sitl, relay):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass
        if down is not None:
            down.join(timeout=3.0)
        if up is not None:
            up.join(timeout=3.0)
        log("session closed (down %d B, up %d B)"
            % (down.total if down is not None else 0,
               up.total if up is not None else 0))


def main():
    ap = argparse.ArgumentParser(
        description="HEXA4G fake ESP32: dials SITL and the relay, pipes "
                    "bytes both ways (SITL-in-the-loop bridge emulator).")
    ap.add_argument("--sitl", default="127.0.0.1:5760",
                    help="SITL TCP endpoint to dial, host:port "
                         "(default 127.0.0.1:5760)")
    ap.add_argument("--relay", default="127.0.0.1:5701",
                    help="relay drone port to dial, host:port "
                         "(default 127.0.0.1:5701)")
    ap.add_argument("--token", default="hexa4g",
                    help="auth token for the HEXA4G-KEY line (default hexa4g)")
    ap.add_argument("--once", action="store_true",
                    help="exit when the session drops instead of redialing")
    args = ap.parse_args()

    while True:
        try:
            run_session(args)
        except KeyboardInterrupt:
            log("interrupted, exiting")
            return
        except OSError as exc:
            log("link error: %s" % exc)
        if args.once:
            return
        log("redialing both ends in %.0f s (Ctrl-C to quit)"
            % RECONNECT_DELAY_S)
        try:
            time.sleep(RECONNECT_DELAY_S)
        except KeyboardInterrupt:
            log("interrupted, exiting")
            return


if __name__ == "__main__":
    main()
