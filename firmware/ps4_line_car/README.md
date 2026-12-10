# PS4 line tracking car

Two-wheel car with a claw (and optionally a ball holder) and a servo-triggered gun, driven
from a DualShock 4 over Bluetooth Classic. It can also follow a line by
itself. Built on the Windify SRC Kit libraries of this repository (linked in
place, see `platformio.ini`). Design notes: [PLAN.md](PLAN.md).

## Current build and handoff

State of this branch (`test/esp32`), single ESP32 as the brain of everything:

- **Hardware in this build:** 2 motors with encoders (DRV8871), 5 eye TCRT5000
  module, TD-8120MG gun, 2x MG90S (claw lift, claw), NodeMCU ESP32.
  The HC-SR04 and the ball holder servo are **not fitted**: they are switched
  off with `SONAR_ENABLED` and `HOLDER_ENABLED` in `src/config.h` (both
  `false`). Set them to `true` to bring the parts back.
- **Line eye pins:** this NodeMCU has no GPIO36/39 (VP/VN), so eyes 1 and 2
  are on **GPIO33 and GPIO25**. Set in `LINE_EYE_PINS` (`src/config.h`);
  use `{36, 39, 34, 35, 32}` on a board that has VP/VN. GPIO25 is an ADC2 pin,
  fine with Bluetooth Classic.
- **Flashed and booting** on the bench (no errors, pairing prompt shown).
  **Not yet verified:** DS4 pairing, servos, motors, encoders, line sensor
  (the first-run list below is the test plan).
- **Open problems seen on the bench:**
  - **Left motor does not spin**, right motor is fine with the same firmware
    and pins. Suspects: left DRV8871 module, left motor or its wires, VM
    wire. Swap the two motors between the drivers to find out which.
  - **Reset loop when powered from USB only** with servos, motors and
    encoders wired (`rst:0x3 SW_RESET`, USB port drops). Probably low supply
    voltage; connect the battery rails first. Not confirmed.
- **Related, not in this branch:** the split ESP32 + AT32 design
  (`firmware/ps4_link_car`) and the servo test (`firmware/servo_test`) are
  separate work.

## Build and flash

```sh
cd firmware/ps4_line_car
pio run -t upload        # build and flash (hold BOOT if the upload does not start)
pio device monitor       # serial console, 115200 baud
```

The first build downloads ESP-IDF and recompiles it with the Bluetooth
Classic HID host. That takes several minutes; later builds take seconds.

If you change `custom_sdkconfig` in `platformio.ini`, delete
`sdkconfig.esp32dev` before building, otherwise the old file wins.

## Parts

| Part | Qty |
|---|---|
| NodeMCU ESP32 (ESP32-WROOM-32) | 1 |
| DRV8871 motor driver module | 2 |
| JGA25-370 12 V 130 RPM motor with Hall encoder, 65 mm wheel | 2 |
| LM2596 buck module | 3 |
| 5 channel TCRT5000 module, digital outputs | 1 |
| HC-SR04 (optional, not fitted) | 0 |
| TD-8120MG servo (gun) | 1 |
| MG90S servo (claw, claw lift; ball holder optional) | 2 |
| 3S Li-ion pack (3x 18650), switch, 7.5 A fuse | 1 |
| Resistors: 5x 10 kΩ, 5x 15 kΩ (line sensor), 1 kΩ + 2 kΩ (HC-SR04) | |
| Capacitors: 2x 100 µF (≥ 25 V), 470 µF and 1000 µF (≥ 10 V) | |

## Wiring

**Before you connect anything:** set each LM2596 with a meter, with no load
attached: #1 to 5.0 V, #2 to 5.5 V, #3 to 6.0 V. A buck module straight out
of the bag can put out the full battery voltage and kill whatever you plug
into it.

### 1. Power

```
3S pack + ── switch ── 7.5 A fuse ──┬── DRV8871 left  VM   (+100 µF across VM/GND)
                                    ├── DRV8871 right VM   (+100 µF across VM/GND)
                                    ├── LM2596 #1 IN+  -> 5.0 V  "5V logic"
                                    ├── LM2596 #2 IN+  -> 5.5 V  "MG90S rail"   (+470 µF)
                                    └── LM2596 #3 IN+  -> 6.0 V  "gun rail"     (+1000 µF)
3S pack − ── common ground: every GND below joins here
```

| From | To |
|---|---|
| LM2596 #1 OUT+ (5.0 V) | NodeMCU **VIN** (5V pin, not 3V3), HC-SR04 VCC, TCRT5000 VCC |
| LM2596 #2 OUT+ (5.5 V) | red wire of the 3 MG90S |
| LM2596 #3 OUT+ (6.0 V) | red wire of the TD-8120MG |
| every OUT− and IN− | common ground |
| NodeMCU GND | common ground |

Grounds must all be joined, otherwise the servo and sensor signals have no
reference. Run the servo grounds back to the battery minus with their own
wires instead of through the NodeMCU.

You can keep USB plugged in while the battery is on for flashing and
logging; most NodeMCU boards have a diode on the USB 5 V. Check yours if
you are not sure.

### 2. Motors and encoders

The JGA25-370 encoder cable usually has 6 wires: motor +, motor −, encoder
VCC, encoder GND, A (C1), B (C2). Colours differ between sellers; check the
label on the encoder board.

| Signal | Left motor | Right motor |
|---|---|---|
| DRV8871 IN1 | GPIO4 | GPIO19 |
| DRV8871 IN2 | GPIO17 | GPIO21 |
| DRV8871 OUT1 / OUT2 | motor + / − | motor + / − |
| DRV8871 VM / GND | battery (after fuse) / ground | battery (after fuse) / ground |
| Encoder VCC | NodeMCU **3V3** | NodeMCU **3V3** |
| Encoder GND | ground | ground |
| Encoder A | GPIO18 | GPIO23 |
| Encoder B | GPIO5 | GPIO22 |

Power the encoders from 3V3, not 5 V: their outputs swing to their supply
and the ESP32 inputs are not 5 V tolerant.

### 3. Servos

| Servo | Port | Signal (orange) | Red | Brown |
|---|---|---|---|---|
| TD-8120MG gun trigger | S2 | GPIO26 | gun rail 6.0 V | ground |
| MG90S claw lift | S1 | GPIO27 | MG90S rail 5.5 V | ground |
| MG90S claw | S3 | GPIO14 | MG90S rail 5.5 V | ground |
| MG90S ball holder (optional, off by default) | S4 | GPIO13 | MG90S rail 5.5 V | ground |
| Auxiliary positional servo | GPIO | GPIO13 | supply rated for the fitted servo | common ground |

The auxiliary servo uses GPIO13 while `HOLDER_ENABLED` is false. Its 50 Hz
signal uses LEDC channel 6. Its configured pulse range is 800–1800 us,
with 800 us at startup and on R3. Calibrate the angle range for the fitted
servo and linkage. GPIO14 puts out a short pulse train at reset, so the claw
may twitch once at power-up.

### 4. Line sensor (5 x TCRT5000, digital outputs, 5 V)

The module runs at 5 V, so each output needs a divider to bring it below
3.3 V:

```
module Dn ── 10 kΩ ──┬── GPIO
                     └── 15 kΩ ── ground
```

| Eye (seen from above, car facing forward) | Module pin | GPIO (NodeMCU label) |
|---|---|---|
| 1 outer left | D1 | GPIO33 (GPIO36 / VP on boards that have it) |
| 2 left | D2 | GPIO25 (GPIO39 / VN on boards that have it) |
| 3 centre | D3 | GPIO34 |
| 4 right | D4 | GPIO35 |
| 5 outer right | D5 | GPIO32 |
| VCC / GND | | 5V logic / ground |

- Mount the eyes 3–8 mm above the floor.
- Turn each channel's potentiometer until its LED switches cleanly between
  the line and the floor.
- With a meter, a high output must read between 1.5 V and 3.3 V at the GPIO.
  In ADC mode the firmware starts with `LINE_ADC_THRESHOLD` and
  `LINE_ADC_INVERTED` from `src/config.h`. Use `Share` to calibrate each eye
  on the track when those settings need adjustment.

### 5. HC-SR04 (optional, not fitted in this build)

Only needed with `SONAR_ENABLED = true`.

| HC-SR04 | Connect to |
|---|---|
| VCC | 5V logic |
| GND | ground |
| TRIG | GPIO15 (direct, 3.3 V is enough) |
| ECHO | 1 kΩ to GPIO12, plus 2 kΩ from GPIO12 to ground |

The divider is required: ECHO is 5 V. It also keeps GPIO12 low at boot.
GPIO12 high at boot selects the wrong flash voltage and the board will not
start.

### 6. Pins left free

GPIO25 and GPIO33 (reserved for I2C, e.g. an MPU-6050 later). Do not use
GPIO0, 1, 3 (boot / USB serial) or 6–11 (flash).

### Boot troubleshooting

If the NodeMCU reset-loops or will not flash with everything connected:
- Unplug the HC-SR04 ECHO wire. If that fixes it, the 2 kΩ to ground is
  missing (GPIO12).
- A brownout message on the console means a supply dips. Check that the
  servos are on their own rails and not on the 5V logic rail.

## Controls (DualShock 4)

Pair once: hold **SHARE + PS** until the light bar flashes fast. After that,
pressing PS reconnects. The board only accepts the first controller it pairs
with until it is reset.

| Input | Action |
|---|---|
| Left stick | drive: up/down speed, left/right turn |
| R2 hold | boost (100 %, default 60 %) |
| L2 hold | precision (30 %) |
| Right stick up/down (hold) | increase / decrease auxiliary servo pulse within 800–1800 us; release to hold |
| D-pad up / down (hold) | raise / lower the claw lift |
| D-pad left / right (hold) | close / open the claw gradually |
| Circle | claw fully open / closed |
| Triangle | ball holder up (dump), only with `HOLDER_ENABLED` |
| Cross | ball holder down (load), only with `HOLDER_ENABLED` |
| **L1 hold + R1** | each press switches the gun servo between 500 and 2500 us, holding that endpoint |
| **L1 hold + Up** | start / cancel the SRC1 autonomous route, with the left stick released |
| Options | press to start line following from manual with the left stick released, press again to stop |
| Share | optional ADC calibration (car spins in place) |
| Square | emergency stop |
| L3 | obstacle guard on / off (only with `SONAR_ENABLED`) |
| R3 | all servos to their start position |

- **Controller lost:** both wheels brake within 5 ms, line following stops
  and the gun goes back to rest. Nothing drives until the DS4 reconnects.
- **Obstacle guard (on at boot):** forward speed drops from 30 cm and stops
  at 12 cm. Reverse and turning in place still work. While line following,
  the car waits for the obstacle to clear (16 cm), then carries on.
- **Line following** stops by itself on a full-width black bar (finish),
  when the line stays lost for 1.5 s, or as soon as you move the left stick.

The L1 + Up route waits for all five eyes or exactly one eye on black. It follows
the main line to the three-left-eye junction, turns left into the barrier branch,
advances the axle to the line end and continues another 500 ms, then reverses the measured encoder
distance and restores its main-line heading. At each of three four-left-eye
junctions it turns left, follows the branch to its end, closes the claw to 500 us,
raises the lift to 1500 us, turns right 70 degrees, lowers the lift to 500 us and
opens the claw to 1500 us. It restores the branch heading, follows the line in
reverse to the junction, restores the main heading and proceeds to the next
branch. After three deliveries it follows the line to the finish bar or line end
and advances the axle to that point before stopping.
Junctions and line ends are referenced to the first sensor detection, including
travel during sensor confirmation. The sensor row is 205 mm ahead of the axle.
The claw tip is 250 mm ahead of the axle, so the pickup alignment backs the axle
to 45 mm behind its position at end-of-line detection, assuming the object is
at the line end. Encoder distance determines these moves at the current speed.
Square, L1 + Up, a left-stick override or controller loss aborts the route.
`PROGRAM_*`, `TRACK_WIDTH_MM`, `TURN_ANGLE_CORRECTION` and
`LINE_SENSOR_TO_AXLE_MM` in `src/config.h` set the route geometry and timing.

- **Status LED (GPIO2):** fast blink = no controller, steady = manual,
  slow blink = line following, flicker = calibrating.

## Serial console

| Command | Action |
|---|---|
| `r` | toggle raw line sensor stream |
| `t` | toggle telemetry (mode, distance, wheel RPM, line position) |
| `s <n> <us>` | move servo n (0 gun, 1 claw lift, 2 claw, 3 holder, 4 auxiliary) to a pulse within its configured limits |
| `p` | print the servo pulses |
| `?` | help |

## First run

Do these with the wheels off the ground. Settings are in `src/config.h`.

1. **Controller.** Flash, open the monitor, pair the DS4. The LED goes
   steady and the console prints `controller connected`.
2. **Motors.** Push the left stick up slowly. Both wheels must turn forward.
   If one turns backwards, set `INVERT_LEFT_MOTOR` / `INVERT_RIGHT_MOTOR`.
3. **Encoders.** Send `t`. While driving forward, both RPM values must be
   positive; otherwise set `INVERT_*_ENCODER`. Turn a wheel 10 times by
   hand: the counts should match `10 x 44 x GEAR_RATIO`. If not, correct
   `GEAR_RATIO`.
4. **Servos.** For each servo, step it with `s <n> <us>` to find the pulses
   where it reaches its end stops. Put those numbers in `config.h`: end stops
   (`minUs` / `maxUs`), claw open/closed, holder load/dump, home positions.
   The gun is preset to 500 µs rest and 2500 µs fire.
5. **Distance.** Only with `SONAR_ENABLED`: with `t` on, check the HC-SR04
   distance against a ruler. Skip this step in the current build.
6. **Line sensor.** Send `r` and pass a black line under each eye. Readings
   must change in order, eye 1 to eye 5.
7. **Run.** Put the centre eye on the line, release the left stick and press
   Options. If the eyes miss the line, use Share from manual mode with the
   centre eye on the line to calibrate, then reposition the car and press
   Options again.
8. **Tune.** With `LINE_KI` and `LINE_KD` at zero, adjust `LINE_KP` until the
   car follows the line. Raise `LINE_KD` to reduce oscillation. Use `LINE_KI`
   to trim steady drift. Raise `LINE_BASE_SPEED` in `src/config.h` last.
