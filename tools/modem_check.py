# modem_check.py - probe a SIM7600 over its USB AT port and report SIM/network health.
# Usage: python tools\modem_check.py [COMxx]
# Without an argument it scans all SimTech COM ports and finds the one answering "AT".
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("pyserial missing: pip install pyserial")
    sys.exit(1)

BAUD = 115200

COMMANDS = [
    ("ATI",          "Module identification"),
    ("AT+CGMR",      "Firmware version"),
    ("AT+CICCID",    "SIM ICCID (SIM detected?)"),
    ("AT+CPIN?",     "SIM ready / PIN lock"),
    ("AT+CNUM",      "Own number (may be empty)"),
    ("AT+CSQ",       "Signal quality (want >=10, 99=unknown)"),
    ("AT+COPS?",     "Registered operator"),
    ("AT+CREG?",     "Network registration (2G/3G)"),
    ("AT+CEREG?",    "EPS/LTE registration (authoritative on 4G)"),
    ("AT+CPSI?",     "Radio: RAT / band / RSRP"),
    ("AT+CGDCONT?",  "PDP contexts (APN)"),
]


def send(port, cmd, timeout=3.0):
    port.reset_input_buffer()
    port.write((cmd + "\r").encode())
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            buf += chunk
            if b"OK\r\n" in buf or b"ERROR" in buf:
                break
        else:
            time.sleep(0.05)
    return buf.decode(errors="replace").strip()


def find_at_port():
    candidates = []
    for p in list_ports.comports():
        desc = (p.description or "") + " " + (p.hwid or "")
        if "1E0E" in desc.upper() or "SIMTECH" in desc.upper() or "SIMCOM" in desc.upper():
            candidates.append(p.device)
    # Prefer ports whose description mentions AT
    for p in list_ports.comports():
        if "AT" in (p.description or "").upper() and p.device in candidates:
            candidates.remove(p.device)
            candidates.insert(0, p.device)
    return candidates


def probe(dev):
    try:
        port = serial.Serial(dev, BAUD, timeout=0.2, write_timeout=2)
    except Exception as e:
        print("  %s: cannot open (%s)" % (dev, e))
        return None
    try:
        resp = send(port, "AT", timeout=1.5)
        if "OK" in resp:
            return port
        port.close()
    except Exception:
        try:
            port.close()
        except Exception:
            pass
    return None


def main():
    if len(sys.argv) > 1:
        devices = [sys.argv[1]]
    else:
        devices = find_at_port()
        if not devices:
            print("No SimTech COM ports found. Are drivers installed? (Device Manager should show")
            print("'SimTech HS-USB AT Port' etc. If you see 'SimTech, Incorporated' with a warning")
            print("icon, run the driver installer first.)")
            sys.exit(2)
        print("SimTech candidate ports: %s" % ", ".join(devices))

    port = None
    for dev in devices:
        print("Probing %s ..." % dev)
        port = probe(dev)
        if port:
            print("AT port found: %s\n" % dev)
            break
    if not port:
        print("No port answered AT. Try each port manually: python tools\\modem_check.py COMxx")
        sys.exit(3)

    send(port, "ATE0")  # echo off for clean output
    for cmd, why in COMMANDS:
        resp = send(port, cmd)
        resp = resp.replace("\r\n", " | ").strip(" |")
        print("%-12s %-38s -> %s" % (cmd, "(" + why + ")", resp))

    print("\nVerdict hints:")
    print("  +CPIN: READY        = SIM good.  SIM PIN = locked (unsupported, disable PIN).")
    print("  +CSQ: n,99 with n>=10 = usable signal. n=99 = no signal / antenna missing.")
    print("  +CEREG: 0,1 or 0,5  = registered on LTE. 0,2 = searching. 0,3 = denied.")
    print("  +CPSI: LTE,Online   = camped on 4G; note the band for antenna planning.")
    port.close()


if __name__ == "__main__":
    main()
