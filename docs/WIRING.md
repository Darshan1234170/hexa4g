# HEXA4G Wiring Guide

Hardware wiring for the 4G MAVLink telemetry bridge:
Pixhawk 2.4.8 (TELEM2) <-> ESP32 bridge <-> SIM7600G-H LTE modem.

This document covers BOTH supported bridge boards:

- **ESP32-S3 N16R8** (primary target)
- **Classic ESP32** (DevKit-style, fallback target)

Read the whole document before soldering anything. The three mistakes that
destroy hardware or produce "impossible" bugs are, in order:

1. Powering the SIM7600 from a weak source (USB, Pixhawk, ESP32 3V3).
2. Feeding 3.3 V UART into a 1.8 V-native modem pin (no level shifter).
3. Wiring TX to TX instead of TX to RX.

---

## 1. System chain (ASCII overview)

```
 +--------------------+        +---------------------+        +------------------+
 |  Pixhawk 2.4.8     |  UART  |  ESP32 bridge       |  UART  |  SIM7600G-H      |
 |  (ArduCopter)      |<------>|  (S3 or classic)    |<------>|  LTE cat-4 modem |
 |  TELEM2, MAVLink1  | 115200 |  hexa4g_bridge.ino  | 115200 |  transparent TCP |
 +--------------------+        +---------------------+        +--------+---------+
          |                              |                             |
          | GND (signal only)            | GND                         | LTE antenna
          +-------------+----------------+--------------+              |
                        |                               |         ( 4G network,
                 +------+-------+                +------+------+   dials OUT
                 |  5V BEC      |--- 5V 18AWG -->|  SIM7600    |   through CGNAT )
                 |  3A cont /   |--- 5V 22AWG -->|  ESP32 VIN  |        |
                 |  5A peak     |  (star ground  +-------------+        v
                 +------+-------+   at the BEC)                  +-------------+
                        |                                        | Relay server|
                  Main flight pack                               | (PC or VPS) |
                                                                 |  :5701      |
                                                                 +------+------+
                                                                        |
                                                    +-------------------+---------------+
                                                    |                                   |
                                             Mission Planner                     Web dashboard
                                             (TCP 127.0.0.1:5760)               (HTTP :8080)
```

Data flow: the flight controller speaks MAVLink on TELEM2; the ESP32 shovels
bytes both ways between the FC UART and the modem UART; the SIM7600 holds a
transparent TCP socket to the relay server. Nothing on the drone ever listens
for inbound connections -- the modem always dials out.

---

## 2. Pixhawk TELEM2 connector (DF13 6-pin)

The Pixhawk 2.4.8 TELEM2 port is a DF13 6-pin connector. Pin 1 is the pin
nearest the small triangle / red wire on standard cables.

| Pin | Signal      | Direction       | Typical wire color * | Use in this build            |
|-----|-------------|-----------------|----------------------|------------------------------|
| 1   | 5V          | out (from Pixhawk) | Red               | **DO NOT USE** (see Sec. 6)  |
| 2   | TX (MCU out)| Pixhawk -> ESP32 | Black (3DR) / orange (clone) | -> ESP32 `PIN_FC_RX` |
| 3   | RX (MCU in) | ESP32 -> Pixhawk | Black (3DR) / yellow (clone) | <- ESP32 `PIN_FC_TX` |
| 4   | CTS         | flow control    | Black / green        | Leave unwired                |
| 5   | RTS         | flow control    | Black / blue         | Leave unwired                |
| 6   | GND         | --              | Black                | Common ground                |

\* **Wire colors are NOT standardized.** Genuine 3DR cables are red + five
black wires; clone cables use random rainbow ordering. Always identify pins by
POSITION counting from pin 1 (the red wire / connector key), never by color.
Verify with a continuity check to the pin on the connector shell.

Flow control is disabled in the FC parameters (`BRD_SER2_RTSCTS=0`), so CTS
and RTS stay unwired.

### Cross-wire warning (TX -> RX, RX -> TX)

UART lines always cross: one device's TX goes to the other device's RX.

```
   Pixhawk TELEM2                ESP32
   pin 2  TX  ------------------>  PIN_FC_RX   (ESP32 listens here)
   pin 3  RX  <------------------  PIN_FC_TX   (ESP32 talks here)
   pin 6  GND <----------------->  GND
```

If you wire TX-to-TX the link is silent (no data, no damage at 3.3 V, but it
looks exactly like a dead port). If you see zero bytes from the FC in the
bridge's `status` output, swap pins 2 and 3 first before debugging anything
else. The same crossing rule applies on the modem side: SIM7600 **TXD** goes
to the ESP32 **modem RX** pin, SIM7600 **RXD** to the ESP32 **modem TX** pin.

---

## 3. Pin map: ESP32-S3 N16R8 (primary)

Matches `firmware\hexa4g_bridge\config.h` (S3 branch).

| ESP32-S3 GPIO | config.h macro    | Connects to                     | Direction            |
|---------------|-------------------|---------------------------------|----------------------|
| GPIO18        | `PIN_FC_RX`       | Pixhawk TELEM2 pin 2 (TX)       | FC -> ESP32          |
| GPIO17        | `PIN_FC_TX`       | Pixhawk TELEM2 pin 3 (RX)       | ESP32 -> FC          |
| GPIO16        | `PIN_MODEM_RX`    | SIM7600 TXD                     | modem -> ESP32       |
| GPIO15        | `PIN_MODEM_TX`    | SIM7600 RXD                     | ESP32 -> modem       |
| GPIO8         | `PIN_MODEM_DTR`   | SIM7600 DTR (optional)          | ESP32 -> modem       |
| GPIO9         | `PIN_MODEM_PWRKEY`| SIM7600 PWRKEY (optional)       | ESP32 -> modem       |
| GPIO48        | `PIN_STATUS_LED`  | On-board RGB LED (WS2812)       | --                   |
| GND           | --                | TELEM2 pin 6 + SIM7600 GND + BEC ground | common       |
| 5V / VIN      | --                | BEC 5V output (22AWG)           | power in             |

## 4. Pin map: classic ESP32 (fallback)

Matches `firmware\hexa4g_bridge\config.h` (non-S3 branch).

> **Use a WROOM board.** On WROVER modules GPIO16/17 are claimed by the
> on-module PSRAM -- this pin map (which uses 16/17 for the FC UART) will not
> work on a WROVER.

| ESP32 GPIO | config.h macro    | Connects to                     | Direction            |
|------------|-------------------|---------------------------------|----------------------|
| GPIO16     | `PIN_FC_RX`       | Pixhawk TELEM2 pin 2 (TX)       | FC -> ESP32          |
| GPIO17     | `PIN_FC_TX`       | Pixhawk TELEM2 pin 3 (RX)       | ESP32 -> FC          |
| GPIO26     | `PIN_MODEM_RX`    | SIM7600 TXD                     | modem -> ESP32       |
| GPIO27     | `PIN_MODEM_TX`    | SIM7600 RXD                     | ESP32 -> modem       |
| GPIO25     | `PIN_MODEM_DTR`   | SIM7600 DTR (optional)          | ESP32 -> modem       |
| GPIO33     | `PIN_MODEM_PWRKEY`| SIM7600 PWRKEY (optional)       | ESP32 -> modem       |
| GPIO2      | `PIN_STATUS_LED`  | On-board blue LED               | --                   |
| GND        | --                | TELEM2 pin 6 + SIM7600 GND + BEC ground | common       |
| 5V / VIN   | --                | BEC 5V output (22AWG)           | power in             |

### DTR and PWRKEY (optional but recommended)

- **DTR** lets the firmware escape transparent data mode with a clean hardware
  pulse instead of the slower `+++` guard-time sequence. Wire it if your
  breakout exposes DTR.
- **PWRKEY** lets the firmware hard power-cycle a wedged modem (reconnect
  ladder attempt 10+). Without it, a truly hung modem needs a manual power
  cycle.
- If you leave either unwired, set the corresponding pin to `-1` in
  `config.h` (or leave the default and simply do not connect the wire only if
  the breakout pin is truly floating -- setting `-1` is safer). The firmware
  handles `-1` by falling back to `+++` escape and skipping hardware resets.

---

## 5. Power plan (the part most builds get wrong)

The SIM7600 draws up to **2 A bursts** during LTE transmit slots. Average
current is modest (100-300 mA) which fools people into using weak supplies.

### Required supply

- Dedicated **5 V BEC, 3 A continuous / 5 A peak**, fed from the main flight
  pack (not from a receiver rail, not from another device's pass-through).
- **SIM7600 breakout 5V input:** 18AWG twisted pair from the BEC. Keep it
  short.
- **Bulk capacitance at the modem:** 470-1000 uF low-ESR electrolytic PLUS a
  100 nF ceramic, both within **5 cm** of the modem's power input pins. The
  electrolytic rides out the 2 A TX bursts; the ceramic kills RF hash.
- **ESP32 5V/VIN pin:** separate 22AWG pair from the same BEC.

### Star ground

All grounds meet at ONE point: the BEC output negative terminal.

```
                     +-- 18AWG twisted --> SIM7600 breakout (5V + GND)
   BEC 5V out -------+
   BEC GND (STAR) ---+-- 22AWG ----------> ESP32 VIN + GND
                     |
                     +-- signal GND only -> Pixhawk TELEM2 pin 6
```

- The Pixhawk connection contributes **only TX, RX and GND** -- its GND wire
  is a signal reference, not a current path. Never route modem return current
  through the Pixhawk.
- Star grounding prevents ground loops that show up as compass interference
  and UART framing errors.
- Twist the modem power pair (5V + GND) along its whole length -- this
  cancels the magnetic field from the 2 A bursts (see RF section).

### NEVER power the modem from:

| Forbidden source            | Why it fails                                             |
|-----------------------------|----------------------------------------------------------|
| USB port (PC or charger)    | 500 mA budget; browns out on the first LTE TX burst      |
| Pixhawk TELEM2 pin 1 (5V)   | Rail is shared and current-limited; can reboot the FC    |
| ESP32 3V3 regulator          | Tiny LDO, wrong voltage, instant brownout                |
| Receiver / servo rail       | Shared with servos; voltage sags on control inputs       |

**Brownout symptom -- read this before you blame the firmware:** an
under-powered SIM7600 boots fine, prints `RDY`, reads the SIM, and then
resets **exactly at network registration**, because registration is the first
moment the PA transmits at full power. The log shows an endless loop of
`RDY / +CPIN: READY / ...` followed by silence and another `RDY`. This looks
precisely like a firmware or SIM bug. It is the power supply. If the modem
never gets past `M_WAIT_NET` and you see repeated boot URCs, fix power first.

The ESP32 may be powered from USB **during bench flashing/debugging only**,
with the modem on its BEC. In flight both run from the BEC. Never connect
USB 5V and BEC 5V to the ESP32 VIN at the same time unless your dev board has
a protection diode (most classic DevKits do; verify on yours).

---

## 6. UART level check (1.8 V vs 3.3 V) -- do this BEFORE wiring data lines

The SIM7600 **module** UART is natively **1.8 V**. Most breakout boards add a
level shifter to 3.3 V, but not all, and some route both shifted and raw pins.
Driving a raw 1.8 V pin with the ESP32's 3.3 V TX can damage the modem.

Procedure (multimeter, DC volts):

1. Power the SIM7600 breakout from the BEC. Do NOT connect any data wires yet.
2. Wait for the modem to boot (status/net LED activity).
3. Measure the breakout's **TXD pin to GND**. UART idles high, so an idle TXD
   sits at the logic-high voltage:
   - **~3.3 V** -> the breakout level-shifts. Safe to wire directly to the
     ESP32.
   - **~1.8 V** -> raw module levels. You MUST insert a level shifter
     (TXB0108 or similar) on TXD, RXD, and DTR. Do not "try it anyway".
4. If in doubt, also check the breakout schematic/silkscreen for "3.3V TTL"
   or a shifter IC near the UART header.

---

## 7. RF and antenna placement

LTE transmit bursts are strong enough to jam your own GPS and glitch your RC
link if the geometry is wrong. On NTC, **Band 3 uplink (1710-1785 MHz)** sits
closest to GPS L1 (1575.42 MHz) of any common band -- separation matters and
must be tested on the actual carrier/SIM you will fly with.

Placement rules:

- **LTE antenna: below the frame plate**, radiating downward/outward, with the
  frame plate acting as a partial shield toward the GPS.
- **>= 25-30 cm** from BOTH SE100 GPS antenna masts. More is better. Verify by
  watching reported sat count / HDOP with the modem idle vs streaming.
- **>= 15-20 cm** from the 2.4 GHz RC receiver and its antennas.
- **>= 10-15 cm** between the modem (and its power wiring) and any compass
  (external GPS/compass mast and the FC's internal compass).
- **Twist the modem power pair** its entire length -- the 2 A TX bursts through
  an untwisted loop are a magnetic field generator right next to your
  magnetometers.
- **Re-run compass calibration with the modem powered and actively
  streaming** (connected to the relay), not just powered. Then check compass
  interference (Mission Planner motor/compass test) with the modem streaming.
- Route the LTE antenna coax away from GPS coax; never cable-tie them into
  the same bundle.

Bench acceptance test: with GPS 3D fix and the modem idle, note sats/HDOP.
Start the bridge so the modem streams continuously for 5 minutes. Sats should
not drop by more than 1-2 and HDOP should stay stable. If GPS degrades,
increase separation before flying.

---

## 8. Final pre-power checklist

- [ ] TELEM2 pin 1 (5V, red) is taped off / not connected to anything.
- [ ] TX/RX crossed on BOTH links (FC TX -> ESP32 FC_RX; SIM7600 TXD -> ESP32 MODEM_RX).
- [ ] Modem TXD idle voltage measured: 3.3 V (or shifter installed).
- [ ] BEC rated 3 A cont / 5 A peak; 470-1000 uF + 100 nF within 5 cm of modem power input.
- [ ] Modem power pair twisted, 18AWG; ESP32 feed 22AWG; star ground at BEC.
- [ ] No modem power drawn from USB / Pixhawk / ESP32 3V3.
- [ ] DTR/PWRKEY wired (or `-1` set in config.h for unwired pins).
- [ ] LTE antenna below plate, >= 25-30 cm from GPS masts, >= 15-20 cm from RC RX.
- [ ] Antenna connected BEFORE powering the modem (transmitting without an
      antenna can damage the PA).
- [ ] Compass cal scheduled with modem streaming.

Next: `docs\SETUP.md` for the PC/relay side, and `docs\MISSION_PLANNER.md`
for FC parameters and GCS configuration.
