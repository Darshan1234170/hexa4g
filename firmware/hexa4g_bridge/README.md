# HEXA4G Bridge Firmware -- Build, Flash, First-Boot Setup

Firmware for the ESP32 that bridges Pixhawk TELEM2 (MAVLink1 @ 115200) to a
SIM7600G-H 4G modem in transparent TCP mode, dialing out to the HEXA4G relay
server.

Sketch folder: `C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge\`

| File | Purpose |
|---|---|
| `hexa4g_bridge.ino` | main sketch: bridge loop, config CLI, LED, watchdog |
| `sim7600.h` / `sim7600.cpp` | SIM7600 AT driver + connection state machine |
| `config.h` | pins, baud rates, buffer sizes, factory defaults |

Supported boards (auto-selected at compile time, no code edits needed):

- **ESP32-S3 N16R8** (primary) -- 16 MB flash, 8 MB OPI PSRAM
- **classic ESP32** (WROOM devkit, fallback) -- do NOT use a WROVER module
  (WROVER PSRAM occupies GPIO16/17, which this pin map uses for the FC UART)

---

## 1. Build + flash with Arduino IDE 2

The esp32 core 3.3.10 is already installed on this PC.

### ESP32-S3 (primary)

1. Open `hexa4g_bridge.ino` in Arduino IDE 2.
2. `Tools > Board > esp32 >` **ESP32S3 Dev Module**
3. Set these Tools menu options (leave everything else at default):

   | Option | Value |
   |---|---|
   | Flash Size | **16MB (128Mb)** |
   | PSRAM | **OPI PSRAM** |
   | USB CDC On Boot | **Enabled** |

   `USB CDC On Boot: Enabled` is REQUIRED -- the log console and config CLI
   live on the native USB port (`Serial`). With it disabled you will see no
   output and cannot configure the device.
4. Plug in the board, pick its COM port under `Tools > Port`.
5. `Sketch > Upload`. If the port does not appear or upload fails, hold
   **BOOT**, tap **RESET**, release **BOOT**, and retry (forces the ROM
   bootloader), then press RESET once after flashing.

### Classic ESP32 (fallback)

1. `Tools > Board > esp32 >` **ESP32 Dev Module**
2. All defaults are fine (4MB flash, no PSRAM options needed).
3. Pick the COM port and upload. On boards without auto-reset circuitry,
   hold **BOOT** while the IDE prints `Connecting...`.

---

## 2. Build + flash with the bundled arduino-cli

Arduino IDE 2 ships its own `arduino-cli.exe`; no separate install needed.
It shares the same core/library storage (`%LOCALAPPDATA%\Arduino15`), so
anything that builds in the IDE builds identically here.

### Command Prompt (cmd.exe)

```bat
set CLI="%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

rem ---- ESP32-S3 N16R8 (CDCOnBoot=cdc == the IDE's "USB CDC On Boot: Enabled") ----
%CLI% compile --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge

rem ---- flash it (replace COM5 with your port; list ports with: %CLI% board list) ----
%CLI% upload -p COM5 --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge

rem ---- classic ESP32 fallback ----
%CLI% compile --fqbn esp32:esp32:esp32 C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge
%CLI% upload -p COM5 --fqbn esp32:esp32:esp32 C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge
```

### PowerShell

```powershell
$cli = "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

# ESP32-S3 N16R8 -- the FQBN MUST be quoted in PowerShell: an unquoted
# comma splits the argument into an array and arduino-cli sees a broken FQBN.
& $cli compile --fqbn "esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc" C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge
& $cli upload -p COM5 --fqbn "esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=cdc" C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge

# classic ESP32
& $cli compile --fqbn esp32:esp32:esp32 C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge
& $cli upload -p COM5 --fqbn esp32:esp32:esp32 C:\Users\ACER\Hexa4G\firmware\hexa4g_bridge
```

Notes:

- `%CLI% board list` (or `& $cli board list`) shows attached boards and ports.
- Add `--output-dir C:\Users\ACER\Hexa4G\firmware\build` to `compile` if you
  want to keep the .bin files.
- The S3 flags map 1:1 to the IDE menus: `PSRAM=opi` = "OPI PSRAM",
  `FlashSize=16M` = "16MB (128Mb)", `CDCOnBoot=cdc` = "USB CDC On Boot:
  Enabled" (required for the USB console -- see section 3).

---

## 3. First-boot configuration (USB serial CLI)

The bridge stores its relay host/port, APN, and auth token in flash
(Preferences namespace `hexa4g`). You configure it once over USB -- **no
reflash is ever needed to change servers** (important when moving from LAN
bench testing to a public IP / DuckDNS name / VPS).

1. Leave the board on USB after flashing. Open a serial terminal at
   **115200** baud:
   - Arduino IDE 2: `Tools > Serial Monitor`, line ending "New Line", or
   - PuTTY / any terminal on the same COM port. (The CLI executes a command
     only on a newline/LF; PuTTY's Enter sends a bare CR by default, so
     press **Ctrl+J** after the command, or use a terminal that sends
     LF/CRLF.)
2. Press Enter once; the firmware logs its state continuously and accepts
   line-based commands at any time.
3. Enter your configuration (example: relay on a VPS):

   ```text
   set host 203.0.113.10
   set port 5701
   set apn web
   set token hexa4g
   save
   ```

   - `host` -- relay server IP **or hostname** (the SIM7600 resolves DNS
     names, so a DuckDNS name works). LAN bench default is `192.168.1.100`.
   - `port` -- relay drone dial-in port, `5701` unless you changed the relay.
   - `apn` -- your SIM carrier's APN (Nepal Telecom = `web`).
   - `token` -- must match `AUTH_TOKEN` in `server\relay.py`
     (default `hexa4g`). Sent once as `HEXA4G-KEY <token>` right after the
     TCP connect; the relay drops mismatched connections.
   - `save` -- persists to flash. Until you `save`, changes live in RAM only
     and are lost on reboot.
4. Verify and watch it come up:

   ```text
   show      <- prints the active configuration
   status    <- modem state, RSSI, uptime, bytes each way, drops, reconnects
   reboot    <- restart cleanly with the saved configuration
   ```

5. Other commands: `defaults` restores the `config.h` factory values AND
   clears the saved copy in flash (no `save` needed -- follow with `reboot`
   to bring the link up on the defaults).

### Reading the status LED

| ESP32-S3 (RGB) | classic ESP32 (blue LED) | Meaning |
|---|---|---|
| red | slow blink (1 Hz) | modem init / no SIM / error |
| yellow | fast blink (5 Hz) | registering on network |
| blue | fast blink (5 Hz) | connecting to relay |
| green | solid | connected, bridging |
| purple | slow blink (1 Hz) | backoff between reconnect attempts |

### Quick bench sanity check

1. Start the relay on the PC: `python C:\Users\ACER\Hexa4G\server\relay.py`
2. Watch the bridge USB log walk through SIM check -> registration -> PDP ->
   `CONNECT` -> `connected`; the relay console logs the drone connection and
   `auth OK`.
3. Connect Mission Planner as a **TCP client** to `127.0.0.1:5760`
   (see `docs\MISSION_PLANNER.md`).

---

## 4. Wiring reminders (full details in `docs\WIRING.md`)

- **NEVER** power anything from Pixhawk TELEM2 pin 1 (5V). The SIM7600 draws
  ~2 A bursts during LTE transmit; use a dedicated 5V/3A BEC for the modem
  and the ESP32, star-grounded, with bulk capacitance at the modem input.
- **Level check before wiring**: measure the SIM7600 breakout's idle TXD pin.
  About 3.3V = direct connection is safe. About 1.8V = the breakout does NOT
  level-shift and you need a TXB0108 between it and the ESP32.
- TELEM2 contributes only TX, RX, and GND. Leave CTS/RTS unwired
  (`BRD_SER2_RTSCTS=0`).
- DTR and PWRKEY wires are optional. If you skip one, set its pin macro in
  `config.h` to `-1` so the firmware uses its fallback behavior (`+++`
  escape instead of DTR; no hardware power-cycle rung without PWRKEY).
