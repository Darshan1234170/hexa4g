# modem_data_test.py - prove the SIM7600 can move real data over the carrier:
# set APN, open PDP context, TCP-connect to a public echo server, round-trip a message.
# Usage: python tools\modem_data_test.py [COMxx] [apn]
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM46"
APN = sys.argv[2] if len(sys.argv) > 2 else "web"
ECHO_HOST = "tcpbin.com"
ECHO_PORT = 4242
PAYLOAD = b"HEXA4G-LINK-TEST\n"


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
    print("APN set   :", at(p, 'AT+CGDCONT=1,"IP","%s"' % APN))
    net = at(p, "AT+NETOPEN", 40, "+NETOPEN")
    print("NETOPEN   :", net)
    if "already" in net:
        print("           (stack already open, continuing)")
    print("IP ADDR   :", at(p, "AT+IPADDR"))
    opened = at(p, 'AT+CIPOPEN=0,"TCP","%s",%d' % (ECHO_HOST, ECHO_PORT), 30, "+CIPOPEN")
    print("TCP OPEN  :", opened)
    if "+CIPOPEN: 0,0" not in opened.replace(" ", "").replace("|", ""):
        # tolerate spacing variants; simple check
        if "0,0" not in opened:
            print("FAIL: TCP connect did not succeed. Check APN / data balance.")
            at(p, "AT+NETCLOSE", 10, "+NETCLOSE")
            p.close()
            sys.exit(1)
    p.reset_input_buffer()
    p.write(("AT+CIPSEND=0,%d\r" % len(PAYLOAD)).encode())
    time.sleep(1.5)
    p.write(PAYLOAD)
    time.sleep(6)
    raw = p.read(p.in_waiting or 1) or b""
    text = raw.decode(errors="replace")
    print("SEND+RECV :", text.replace("\r\n", " | "))
    ok = PAYLOAD.strip().decode() in text
    print("ECHO BACK :", "YES - full 4G data path verified" if ok else "not seen (check output above)")
    print("CLOSE     :", at(p, "AT+CIPCLOSE=0", 10, "+CIPCLOSE"))
    print("NETCLOSE  :", at(p, "AT+NETCLOSE", 10, "+NETCLOSE"))
    p.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
