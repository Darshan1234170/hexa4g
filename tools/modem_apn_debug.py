# modem_apn_debug.py - diagnose PDP activation failures: re-attach cycle, reject cause, APN variants.
# Usage: python tools\modem_apn_debug.py [COMxx]
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM46"
APN_CANDIDATES = [("IP", "web"), ("IPV4V6", "web"), ("IP", "ncell"), ("IPV4V6", "")]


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


def main():
    p = serial.Serial(PORT, 115200, timeout=1)
    at(p, "ATE0")
    print("attach?   :", at(p, "AT+CGATT?"))
    print("contexts  :", at(p, "AT+CGDCONT?"))

    for pdp_type, apn in APN_CANDIDATES:
        print("\n=== Trying PDP type=%s apn='%s' ===" % (pdp_type, apn))
        print("set ctx   :", at(p, 'AT+CGDCONT=1,"%s","%s"' % (pdp_type, apn)))
        print("detach    :", at(p, "AT+CGATT=0", 15))
        time.sleep(2)
        print("attach    :", at(p, "AT+CGATT=1", 30))
        # poll attach state
        for _ in range(6):
            r = at(p, "AT+CGATT?")
            if "+CGATT: 1" in r:
                break
            time.sleep(3)
        print("attach?   :", at(p, "AT+CGATT?"))
        act = at(p, "AT+CGACT=1,1", 30)
        print("activate  :", act)
        print("cause     :", at(p, "AT+CEER"))
        addr = at(p, "AT+CGPADDR=1")
        print("pdp addr  :", addr)
        if "ERROR" not in act and any(ch.isdigit() for ch in addr.split(",")[-1]):
            netopen = at(p, "AT+NETOPEN", 40, "+NETOPEN")
            print("NETOPEN   :", netopen)
            print("IP ADDR   :", at(p, "AT+IPADDR"))
            if "+NETOPEN: 0" in netopen or "already" in netopen:
                print("\nSUCCESS with type=%s apn='%s'" % (pdp_type, apn))
                at(p, "AT+NETCLOSE", 10, "+NETCLOSE")
                p.close()
                sys.exit(0)
            at(p, "AT+NETCLOSE", 10)
    print("\nAll APN candidates failed. Likely: no data pack/balance on this SIM,")
    print("or carrier requires a specific APN. Check balance (Ncell: dial *101#)")
    print("and confirm mobile data works in a phone with this SIM.")
    p.close()
    sys.exit(1)


if __name__ == "__main__":
    main()
