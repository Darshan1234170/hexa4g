"""HEXA4G automated loopback acceptance test (builder B8).

End-to-end check of the relay + fake drone chain on a single PC:

  fake_drone.py --TCP--> relay.py:5701 --TCP--> this script (raw "GCS" socket on 5760)
                              |
                              +--HTTP--> /api/state on 8080 (dashboard snapshot)

Steps (numbered 0-7, PASS/FAIL printed per step):
  0. Ports 5701 / 5760 / 8080 are free.
  1. Spawn server\\relay.py, wait for all three listeners.
  2. Spawn tools\\fake_drone.py, wait until the relay reports the drone link up.
  3. Raw GCS TCP client on 127.0.0.1:5760 collects 8 s of bytes; pymavlink must
     decode >= 5 distinct message types including HEARTBEAT and GLOBAL_POSITION_INT.
  4. Send an encoded COMMAND_LONG (sysid 255) into the GCS socket; fake_drone
     stdout must report receiving COMMAND_LONG within 5 s.
  5. GET http://127.0.0.1:8080/api/state: link.drone true, mode.name LOITER,
     pos.lat near 27.7, gps[1] non-null.
  6. Kill fake_drone, wait 3 s, restart it; the STILL-OPEN GCS socket must see
     fresh HEARTBEATs within 10 s (relay survives drone churn).
  7. Teardown (terminate children, close sockets).

Exit code 0 only if every step passes.

Usage (from the project root):
    python tools\\test_e2e.py

Requires: Python 3.9+, pymavlink. relay.py additionally needs aiohttp.
ASCII only. Stdlib + pymavlink only in this file.
"""

import os

# Must be set BEFORE any pymavlink import so the parser accepts MAVLink2.
os.environ.setdefault("MAVLINK20", "1")

import json
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

from pymavlink.dialects.v20 import ardupilotmega as mavdialect

# ---------------------------------------------------------------- constants

HOST = "127.0.0.1"
DRONE_PORT = 5701
GCS_PORT = 5760
HTTP_PORT = 8080

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RELAY_SCRIPT = os.path.join(PROJECT_ROOT, "server", "relay.py")
FAKE_DRONE_SCRIPT = os.path.join(PROJECT_ROOT, "tools", "fake_drone.py")

STATE_URL = "http://%s:%d/api/state" % (HOST, HTTP_PORT)

RELAY_START_TIMEOUT_S = 15.0
DRONE_LINK_TIMEOUT_S = 15.0
COLLECT_SECONDS = 8.0
CMD_ACK_TIMEOUT_S = 5.0
CHURN_DOWN_WAIT_S = 3.0
CHURN_HB_TIMEOUT_S = 10.0

LOG_TAIL_LINES = 25


class StepFail(Exception):
    """Raised inside a step body to abort that step with a reason."""
    pass


# ------------------------------------------------------------- subprocesses

class ChildProc(object):
    """Wraps a spawned python child with a background stdout pump.

    stdout+stderr are merged and captured line by line so the test can both
    grep for expected output (COMMAND_LONG receipt) and dump a tail on
    failure. The child runs with -u so its prints arrive without buffering
    delay -- step 4's 5 s deadline depends on that.
    """

    def __init__(self, name, script_path):
        self.name = name
        self.lines = []
        self._lock = threading.Lock()
        self.proc = subprocess.Popen(
            [sys.executable, "-u", script_path],
            cwd=PROJECT_ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
        )
        self._pump_thread = threading.Thread(target=self._pump, daemon=True)
        self._pump_thread.start()

    def _pump(self):
        try:
            for line in self.proc.stdout:
                with self._lock:
                    self.lines.append(line.rstrip("\r\n"))
        except Exception:
            pass  # pipe closed during teardown -- not interesting

    def alive(self):
        return self.proc.poll() is None

    def mark(self):
        """Index into the captured line list; use with wait_for(since=...)."""
        with self._lock:
            return len(self.lines)

    def wait_for(self, needle, timeout_s, since=0):
        """Return the first captured line at index >= since containing
        needle (case-insensitive), or None on timeout."""
        needle_l = needle.lower()
        deadline = time.time() + timeout_s
        idx = since
        while True:
            with self._lock:
                n = len(self.lines)
                for i in range(idx, n):
                    if needle_l in self.lines[i].lower():
                        return self.lines[i]
                idx = n
            if time.time() >= deadline:
                return None
            time.sleep(0.1)

    def tail(self, n=LOG_TAIL_LINES):
        with self._lock:
            return list(self.lines[-n:])

    def stop(self):
        """terminate -> wait -> kill escalation. Safe to call twice."""
        try:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=5)
        except Exception:
            pass


# ------------------------------------------------------------------ helpers

def port_in_use(port):
    """True if something already occupies the port (listening or bound)."""
    # Connect probe: succeeds only if a listener is present.
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.5)
    try:
        s.connect((HOST, port))
        return True
    except OSError:
        pass
    finally:
        s.close()
    # Bind probe: catches bound-but-not-listening sockets.
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("0.0.0.0", port))
    except OSError:
        return True
    finally:
        s.close()
    return False


def wait_listening(port, timeout_s):
    """Poll-connect until the port accepts, or timeout. Probe sockets are
    closed immediately after connecting."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(0.5)
        try:
            s.connect((HOST, port))
            return True
        except OSError:
            time.sleep(0.25)
        finally:
            s.close()
    return False


def get_state(timeout_s=3.0):
    """GET /api/state and return the parsed JSON dict."""
    with urllib.request.urlopen(STATE_URL, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


def new_parser():
    """Fresh robust MAVLink stream parser (accepts both 0xFE and 0xFD)."""
    p = mavdialect.MAVLink(None)
    p.robust_parsing = True
    return p


def parse_chunk(parser, chunk):
    """Feed bytes; return list of decoded messages, skipping BAD_DATA."""
    out = []
    try:
        msgs = parser.parse_buffer(chunk)
    except Exception:
        return out  # robust_parsing should prevent this; belt and braces
    if msgs:
        for m in msgs:
            if m.get_type() != "BAD_DATA":
                out.append(m)
    return out


def drain_socket(sock, quiet_window_s=0.2):
    """Read and discard whatever is pending on the socket. Returns False if
    the peer closed the connection while draining."""
    old_timeout = sock.gettimeout()
    sock.settimeout(quiet_window_s)
    try:
        while True:
            try:
                data = sock.recv(65536)
            except socket.timeout:
                return True
            if not data:
                return False
    finally:
        sock.settimeout(old_timeout)


def fmt_tail(proc):
    if proc is None:
        return "  (process was never started)"
    lines = proc.tail()
    if not lines:
        return "  (no output captured)"
    return "\n".join("  | " + ln for ln in lines)


# -------------------------------------------------------------------- steps

class TestRun(object):

    def __init__(self):
        self.relay = None
        self.drone = None
        self.gcs_sock = None
        self.results = []  # (step_no, name, "PASS"/"FAIL"/"SKIP", detail)

    # -- result bookkeeping ------------------------------------------------

    def record(self, step_no, name, status, detail=""):
        self.results.append((step_no, name, status, detail))
        line = "STEP %d %s - %s" % (step_no, status, name)
        print(line)
        if detail and status != "PASS":
            for dl in detail.splitlines():
                print("    " + dl)
        sys.stdout.flush()

    def run_step(self, step_no, name, fn):
        """Run one step; on StepFail record FAIL and return False."""
        try:
            detail = fn()
            self.record(step_no, name, "PASS", detail or "")
            return True
        except StepFail as e:
            self.record(step_no, name, "FAIL", str(e))
            return False
        except Exception as e:
            self.record(step_no, name, "FAIL",
                        "unexpected %s: %s" % (type(e).__name__, e))
            return False

    # -- step bodies -------------------------------------------------------

    def step0_ports_free(self):
        busy = [p for p in (DRONE_PORT, GCS_PORT, HTTP_PORT) if port_in_use(p)]
        if busy:
            raise StepFail(
                "port(s) already in use: %s. Close whatever holds them "
                "(old relay.py? Mission Planner? another test run) and retry. "
                "Hint: netstat -ano | findstr \"%s\""
                % (", ".join(str(p) for p in busy),
                   " ".join(str(p) for p in busy)))
        return "ports %d/%d/%d free" % (DRONE_PORT, GCS_PORT, HTTP_PORT)

    def step1_spawn_relay(self):
        if not os.path.isfile(RELAY_SCRIPT):
            raise StepFail("missing %s -- relay not built yet" % RELAY_SCRIPT)
        self.relay = ChildProc("relay", RELAY_SCRIPT)
        # Poll all three listeners. 5701 probes happen BEFORE any drone
        # connects, so the connect+close cannot displace a real drone link.
        for port in (GCS_PORT, HTTP_PORT, DRONE_PORT):
            if not self.relay.alive():
                raise StepFail(
                    "relay.py exited early (rc=%s). Output tail:\n%s"
                    % (self.relay.proc.returncode, fmt_tail(self.relay)))
            if not wait_listening(port, RELAY_START_TIMEOUT_S):
                raise StepFail(
                    "relay did not open port %d within %.0f s. Output tail:\n%s"
                    % (port, RELAY_START_TIMEOUT_S, fmt_tail(self.relay)))
        return "relay up, listeners on %d/%d/%d" % (DRONE_PORT, GCS_PORT,
                                                    HTTP_PORT)

    def step2_spawn_fake_drone(self):
        if not os.path.isfile(FAKE_DRONE_SCRIPT):
            raise StepFail("missing %s -- fake drone not built yet"
                           % FAKE_DRONE_SCRIPT)
        self.drone = ChildProc("fake_drone", FAKE_DRONE_SCRIPT)
        # Readiness gate: relay must report the drone link up before the
        # GCS-side capture starts, otherwise step 3's 8 s window can start
        # before any telemetry flows.
        deadline = time.time() + DRONE_LINK_TIMEOUT_S
        last_err = "no /api/state response yet"
        while time.time() < deadline:
            if not self.drone.alive():
                raise StepFail(
                    "fake_drone.py exited early (rc=%s). Output tail:\n%s"
                    % (self.drone.proc.returncode, fmt_tail(self.drone)))
            try:
                state = get_state()
                if state.get("link", {}).get("drone"):
                    return "drone link up (relay /api/state link.drone=true)"
                last_err = "link.drone still false"
            except Exception as e:
                last_err = "%s: %s" % (type(e).__name__, e)
            time.sleep(0.5)
        raise StepFail(
            "drone link not up within %.0f s (last: %s).\n"
            "fake_drone tail:\n%s\nrelay tail:\n%s"
            % (DRONE_LINK_TIMEOUT_S, last_err, fmt_tail(self.drone),
               fmt_tail(self.relay)))

    def step3_gcs_capture(self):
        self.gcs_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.gcs_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.gcs_sock.settimeout(3.0)
        try:
            self.gcs_sock.connect((HOST, GCS_PORT))
        except OSError as e:
            raise StepFail("could not connect GCS socket to %s:%d: %s"
                           % (HOST, GCS_PORT, e))

        parser = new_parser()
        types_seen = set()
        total_bytes = 0
        self.gcs_sock.settimeout(0.5)
        deadline = time.time() + COLLECT_SECONDS
        while time.time() < deadline:
            try:
                chunk = self.gcs_sock.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                raise StepFail(
                    "relay closed the GCS socket during capture. "
                    "relay tail:\n%s" % fmt_tail(self.relay))
            total_bytes += len(chunk)
            for m in parse_chunk(parser, chunk):
                types_seen.add(m.get_type())

        missing = [t for t in ("HEARTBEAT", "GLOBAL_POSITION_INT")
                   if t not in types_seen]
        if len(types_seen) < 5 or missing:
            raise StepFail(
                "after %.0f s: %d bytes, %d distinct types %s; missing "
                "required: %s.\nfake_drone tail:\n%s\nrelay tail:\n%s"
                % (COLLECT_SECONDS, total_bytes, len(types_seen),
                   sorted(types_seen), missing or "none",
                   fmt_tail(self.drone), fmt_tail(self.relay)))
        return "%d bytes, %d distinct types incl. HEARTBEAT + " \
               "GLOBAL_POSITION_INT: %s" % (total_bytes, len(types_seen),
                                            ", ".join(sorted(types_seen)))

    def step4_uplink_command(self):
        # Encode as GCS sysid 255 (SYSID_MYGCS default). MAV_CMD_REQUEST_MESSAGE
        # asking for AUTOPILOT_VERSION is inert -- the fake drone only needs to
        # log that a COMMAND_LONG arrived.
        enc = mavdialect.MAVLink(None, srcSystem=255, srcComponent=190)
        msg = enc.command_long_encode(
            1, 1,                                   # target system/component
            mavdialect.MAV_CMD_REQUEST_MESSAGE,     # 512
            0,                                      # confirmation
            float(mavdialect.MAVLINK_MSG_ID_AUTOPILOT_VERSION),
            0, 0, 0, 0, 0, 0)
        buf = msg.pack(enc)

        mark = self.drone.mark()
        try:
            self.gcs_sock.sendall(buf)
        except OSError as e:
            raise StepFail("send on GCS socket failed: %s" % e)

        hit = self.drone.wait_for("COMMAND_LONG", CMD_ACK_TIMEOUT_S,
                                  since=mark)
        if hit is None:
            raise StepFail(
                "fake_drone did not report COMMAND_LONG within %.0f s.\n"
                "fake_drone tail:\n%s\nrelay tail:\n%s"
                % (CMD_ACK_TIMEOUT_S, fmt_tail(self.drone),
                   fmt_tail(self.relay)))
        return "fake_drone logged: %s" % hit.strip()

    def step5_api_state(self):
        try:
            state = get_state()
        except Exception as e:
            raise StepFail("GET %s failed: %s: %s"
                           % (STATE_URL, type(e).__name__, e))

        problems = []
        link = state.get("link") or {}
        if link.get("drone") is not True:
            problems.append("link.drone is %r, expected true"
                            % link.get("drone"))

        mode = state.get("mode") or {}
        if mode.get("name") != "LOITER":
            problems.append("mode.name is %r, expected 'LOITER'"
                            % mode.get("name"))

        pos = state.get("pos")
        if not isinstance(pos, dict):
            problems.append("pos is %r, expected object" % (pos,))
        else:
            lat = pos.get("lat")
            if not isinstance(lat, (int, float)) or abs(lat - 27.7) > 0.2:
                problems.append("pos.lat is %r, expected near 27.7" % (lat,))

        gps = state.get("gps")
        if not isinstance(gps, list) or len(gps) < 2 or gps[1] is None:
            problems.append("gps[1] is null/missing (gps=%r)" % (gps,))

        if problems:
            raise StepFail("/api/state mismatches:\n" +
                           "\n".join("- " + p for p in problems) +
                           "\nfull state: " + json.dumps(state))
        return "link.drone=true, mode=LOITER, lat=%.5f, gps[1]=%s" \
               % (pos["lat"], json.dumps(gps[1]))

    def step6_drone_churn(self):
        # Kill the drone feed; the relay and the open GCS socket must survive.
        self.drone.stop()
        time.sleep(CHURN_DOWN_WAIT_S)

        # Flush bytes that were queued before the kill so any HEARTBEAT we
        # count below is genuinely from the restarted drone.
        if not drain_socket(self.gcs_sock):
            raise StepFail(
                "relay closed the GCS socket after the drone died -- GCS "
                "connections must survive drone churn. relay tail:\n%s"
                % fmt_tail(self.relay))

        self.drone = ChildProc("fake_drone", FAKE_DRONE_SCRIPT)

        # Fresh parser: the old byte stream may have been cut mid-frame.
        parser = new_parser()
        self.gcs_sock.settimeout(0.5)
        deadline = time.time() + CHURN_HB_TIMEOUT_S
        while time.time() < deadline:
            if not self.drone.alive():
                raise StepFail(
                    "restarted fake_drone exited early (rc=%s). Tail:\n%s"
                    % (self.drone.proc.returncode, fmt_tail(self.drone)))
            try:
                chunk = self.gcs_sock.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                raise StepFail(
                    "relay closed the GCS socket during drone restart. "
                    "relay tail:\n%s" % fmt_tail(self.relay))
            for m in parse_chunk(parser, chunk):
                if m.get_type() == "HEARTBEAT":
                    return "fresh HEARTBEAT on still-open GCS socket %.1f s " \
                           "after restart" \
                           % (time.time() - (deadline - CHURN_HB_TIMEOUT_S))
        raise StepFail(
            "no HEARTBEAT on the GCS socket within %.0f s of drone restart.\n"
            "fake_drone tail:\n%s\nrelay tail:\n%s"
            % (CHURN_HB_TIMEOUT_S, fmt_tail(self.drone),
               fmt_tail(self.relay)))

    def step7_teardown(self):
        errs = []
        if self.gcs_sock is not None:
            try:
                self.gcs_sock.close()
            except Exception as e:
                errs.append("gcs socket close: %s" % e)
            self.gcs_sock = None
        for name in ("drone", "relay"):
            proc = getattr(self, name)
            if proc is not None:
                try:
                    proc.stop()
                except Exception as e:
                    errs.append("%s stop: %s" % (name, e))
        if errs:
            raise StepFail("; ".join(errs))
        return "children terminated, sockets closed"

    # -- runner ------------------------------------------------------------

    def run(self):
        steps = [
            (0, "ports 5701/5760/8080 free", self.step0_ports_free),
            (1, "spawn relay.py and wait for listeners", self.step1_spawn_relay),
            (2, "spawn fake_drone.py, drone link up", self.step2_spawn_fake_drone),
            (3, "GCS capture 8 s, >=5 msg types decoded", self.step3_gcs_capture),
            (4, "COMMAND_LONG uplink reaches fake drone", self.step4_uplink_command),
            (5, "/api/state snapshot correct", self.step5_api_state),
            (6, "relay survives drone churn", self.step6_drone_churn),
        ]
        all_ok = True
        aborted = False
        try:
            for no, name, fn in steps:
                if aborted:
                    self.record(no, name, "SKIP",
                                "skipped: earlier step failed")
                    continue
                ok = self.run_step(no, name, fn)
                if not ok:
                    all_ok = False
                    aborted = True  # later steps depend on earlier state
        finally:
            # Teardown always runs, even after an exception or Ctrl-C.
            ok = self.run_step(7, "teardown", self.step7_teardown)
            if not ok:
                all_ok = False

        passed = sum(1 for r in self.results if r[2] == "PASS")
        print("-" * 60)
        print("RESULT: %d/%d steps passed -- %s"
              % (passed, len(self.results),
                 "ALL PASS" if all_ok else "FAILURES (see above)"))
        return 0 if all_ok else 1


def main():
    print("HEXA4G end-to-end loopback test")
    print("project root: %s" % PROJECT_ROOT)
    print("python: %s" % sys.executable)
    print("-" * 60)
    run = TestRun()
    return run.run()


if __name__ == "__main__":
    sys.exit(main())
