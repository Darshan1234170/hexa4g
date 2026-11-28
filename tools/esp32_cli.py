# esp32_cli.py - talk to the hexa4g_bridge USB CLI: run commands, print replies.
# Usage: python tools\esp32_cli.py COM27 "show" "set host 1.2.3.4" "save" ...
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM27"
CMDS = sys.argv[2:] or ["show", "status"]


def main():
    p = serial.Serial(PORT, 115200, timeout=0.3)
    time.sleep(0.5)
    boot = p.read(p.in_waiting or 1)
    if boot:
        print("--- pending output ---")
        print(boot.decode(errors="replace"))
    for cmd in CMDS:
        p.reset_input_buffer()
        p.write((cmd + "\n").encode())
        time.sleep(1.2)
        out = p.read(p.in_waiting or 1) or b""
        print("--- %s ---" % cmd)
        print(out.decode(errors="replace").strip())
    p.close()


if __name__ == "__main__":
    main()
