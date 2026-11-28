# modem_dial_relay.py - THE reachability proof: command the SIM7600 (USB AT port)
# to dial the relay's public tunnel address over the live carrier network, send
# the Hexa4G auth line plus real MAVLink heartbeats, and listen for the relay's
# keepalive coming back. Then check the relay's /api/state.
# Usage: python tools\modem_dial_relay.py <host> <port> [COMxx] [token]
import json
import os
import sys
import time
import urllib.request

import serial

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavdialect  # noqa: E402

HOST = sys.argv[1]
PORT = int(sys.argv[2])
COM = sys.argv[3] if len(sys.argv) > 3 else "COM46"
TOKEN = sys.argv[4] if len(sys.argv) > 4 else "hexa4g"


def at(p, cmd, timeout=8, wait_for=None):
    p.reset_input_buffer()
    p.write((cmd + "\r").encode())
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        ch = p.read(p.in_waiting or 1)
        if ch:
            buf += ch
        if wait_for and wait_for.encode() in buf:
            break
        if not wait_for and (b"OK\r\n" in buf or b"ERROR" in buf):
            break
    return buf.decode(errors="replace").replace("\r\n", " | ").strip(" |")


def cipsend(p, payload, timeout=10):
    p.reset_input_buffer()
    p.write(("AT+CIPSEND=0,%d\r" % len(payload)).encode())
    end = time.time() + 5
    buf = b""
    while time.time() < end:
        ch = p.read(p.in_waiting or 1)
        if ch:
            buf += ch
        if b">" in buf:
            break
    p.write(payload)
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        ch = p.read(p.in_waiting or 1)
        if ch:
            buf += ch
        if b"+CIPSEND:" in buf or b"ERROR" in buf:
            break
    return buf


def heartbeat_bytes(seq_src):
    # A real ArduPilot-style HEARTBEAT (hexarotor) so the relay parser counts it.
    hb = mavdialect.MAVLink_heartbeat_message(
        type=13, autopilot=3, base_mode=81, custom_mode=5,
        system_status=4, mavlink_version=3)
    return hb.pack(seq_src)


def main():
    print("== Hexa4G live reachability test ==")
    print("Target: %s:%d via %s (Ncell LTE)" % (HOST, PORT, COM))
    p = serial.Serial(COM, 115200, timeout=0.5)
    at(p, "ATE0")
    at(p, "AT+NETCLOSE", 8, "+NETCLOSE")  # clean slate, ignore errors
    print("APN       :", at(p, 'AT+CGDCONT=1,"IP","web"'))
    net = at(p, "AT+NETOPEN", 40, "+NETOPEN")
    print("NETOPEN   :", net)
    if "+NETOPEN: 0" not in net and "already" not in net:
        print("FAIL: PDP did not open")
        p.close()
        sys.exit(1)
    opened = at(p, 'AT+CIPOPEN=0,"TCP","%s",%d' % (HOST, PORT), 35, "+CIPOPEN")
    print("TCP OPEN  :", opened)
    if "+CIPOPEN: 0,0" not in opened.replace(" ", "").replace("|", "") and "0,0" not in opened:
        print("FAIL: could not reach the tunnel address")
        at(p, "AT+NETCLOSE", 10, "+NETCLOSE")
        p.close()
        sys.exit(1)

    print("AUTH      : sending token line")
    cipsend(p, ("HEXA4G-KEY %s\n" % TOKEN).encode())

    enc = mavdialect.MAVLink(None, srcSystem=1, srcComponent=1)
    downlink = b""
    for i in range(5):
        raw = cipsend(p, heartbeat_bytes(enc))
        downlink += raw
        time.sleep(1.0)
    # collect a few more seconds of inbound (relay 1 Hz keepalive heartbeats)
    end = time.time() + 6
    while time.time() < end:
        ch = p.read(p.in_waiting or 1)
        if ch:
            downlink += ch

    got_inbound = (b"+IPD" in downlink) or (b"RECV FROM" in downlink)
    print("HEARTBEATS: 5 sent")
    print("DOWNLINK  :", "relay keepalive RECEIVED over 4G" if got_inbound
          else "no inbound seen (check relay log)")

    print("CLOSE     :", at(p, "AT+CIPCLOSE=0", 10, "+CIPCLOSE"))
    print("NETCLOSE  :", at(p, "AT+NETCLOSE", 10, "+NETCLOSE"))
    p.close()

    time.sleep(1)
    try:
        with urllib.request.urlopen("http://127.0.0.1:8080/api/state", timeout=5) as r:
            state = json.loads(r.read().decode())
        link = state.get("link", {})
        print("RELAY SAW : drone=%s addr=%s packets_hz=%s bad=%s" % (
            link.get("drone"), link.get("drone_addr"),
            link.get("pkt_hz"), link.get("bad")))
        verdict = got_inbound and (link.get("drone_addr") is not None or link.get("drone"))
    except Exception as e:
        print("RELAY SAW : /api/state unreachable (%s)" % e)
        verdict = got_inbound
    print("\nVERDICT   :", "FULL PATH PROVEN - drone-side can reach the relay over the internet"
          if verdict else "PARTIAL - see notes above")
    sys.exit(0 if verdict else 1)


if __name__ == "__main__":
    main()
