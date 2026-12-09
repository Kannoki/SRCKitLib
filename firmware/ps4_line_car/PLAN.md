# PS4 line tracking car: firmware plan

Status: rev 5. Firmware builds (Classic-only BT) and boots on the bench. Wiring and current state:
README.md. HC-SR04 and the ball holder servo are optional and off (`SONAR_ENABLED`,
`HOLDER_ENABLED` in `config.h`); line eyes 1-2 sit on GPIO33/25 on this board
(`LINE_EYE_PINS`). Motors, servos, line sensor and DS4 not yet verified.

Deliverables:
1. New PlatformIO project `firmware/ps4_line_car/` (firmware).
2. Wiring instructions (README), written once the firmware is finished.
   KiCad schematic deferred.

## 1. Hardware summary

| Part | Qty | Notes |
|---|---|---|
| NodeMCU ESP32 (WROOM-32) | 1 | prototype on modules, RC_Car pin map; BT Classic only (BLE + Wi-Fi off) |
| DRV8871 | 2 | IN1/IN2 PWM, slow decay, VM = battery |
| JGA25-370 12 V 130 RPM + Hall quadrature encoder | 2 | 65 mm wheels, encoder on motor shaft, 11 PPR x4 = 44 counts |
| LM2596 | 3 | 3S Li-ion (9.0–12.6 V) in. #1 logic 5 V, #2 3x MG90S, #3 TD-8120MG only |
| TCRT5000 module, digital out, 5 V | 1 | 5 eyes |
| TD-8120MG servo | 1 | gun trigger: 500 µs rest, 2500 µs fire |
| MG90S servo | 3 | claw, claw lift, ball holder lift |
| HC-SR04 | 1 | 5 V |
| DualShock 4 | 1 | Bluetooth Classic HID via `Windify_SRCKit_Controller` |

## 2. Libraries used (no library source edits)

| Library | Used for |
|---|---|
| `Windify_SRCKit_Core` | tick scheduler, pin map, PID, MCPWM servo outputs |
| `Windify_SRCKit_Encoder` | DRV8871 drive + quadrature encoders, RPM |
| `Windify_SRCKit_LineSensor` | 5 eye read, calibration, line position |
| `Windify_SRCKit_MHSensor` | HC-SR04, interrupt driven, non-blocking |
| `WindifySrcKitServoPwm` (Core) | 4 servo ports. Used instead of `Servo180`: `Servo180::begin` boots at 1500 µs, which would half-pull the gun |
| `Windify_SRCKit_Controller` | DS4 pairing, buttons, sticks |

Not used: `Windify_SRCKit_Robot` (its moves block the loop), `Servo180::moveTo` (blocks).
The firmware does its own non-blocking servo slew.

## 3. GPIO map

Taken as-is from `Windify_SRCKit_Pins.h`. Servo ports and HC-SR04 pins are
hardcoded there, so following it needs no library change.

| GPIO | Signal | Dir | Notes |
|---|---|---|---|
| 4 | Left DRV8871 IN1 | out | LEDC 20 kHz |
| 17 | Left DRV8871 IN2 | out | LEDC 20 kHz |
| 19 | Right DRV8871 IN1 | out | LEDC 20 kHz |
| 21 | Right DRV8871 IN2 | out | LEDC 20 kHz |
| 18 | Left encoder A | in | IRQ, CHANGE |
| 5 | Left encoder B | in | strapping pin, OK: Hall output idles high |
| 23 | Right encoder A | in | IRQ, CHANGE |
| 22 | Right encoder B | in | IRQ, CHANGE |
| 27 | Servo S1: **gun trigger** (TD-8120MG) | out | MCPWM 50 Hz. Quiet at boot, so the gun gets it |
| 26 | Servo S2: **claw lift** (MG90S) | out | MCPWM |
| 14 | Servo S3: **claw** (MG90S) | out | MCPWM. GPIO14 glitches at boot, claw is the harmless choice |
| 13 | Servo S4: **ball holder lift** (MG90S) | out | MCPWM |
| 15 | HC-SR04 TRIG | out | strapping pin, output only after boot |
| 12 | HC-SR04 ECHO | in | **must** go through 1 k / 2 k divider (5 V -> 3.3 V). The divider also keeps GPIO12 low at boot (flash voltage strap) |
| 36 | Line eye 1 (outer left) | in | ADC1, via divider |
| 39 | Line eye 2 | in | ADC1, via divider |
| 34 | Line eye 3 (centre) | in | ADC1, via divider |
| 35 | Line eye 4 | in | ADC1, via divider |
| 32 | Line eye 5 (outer right) | in | ADC1, via divider |
| 2 | onboard LED | out | status blink |
| 25, 33 | free | | reserved I2C (MPU-6050 later) |

Peripheral use: LEDC 4 ch (motors), MCPWM0 1 timer / 2 operators (servos),
ADC1 only (ADC2 is blocked by Bluetooth), 5 GPIO IRQs. No conflicts.

## 4. Power and wiring

```
3S pack 9.0–12.6 V ── switch ── fuse 7.5 A ──┬── DRV8871 L VM (100 µF) ── motor L
                                             ├── DRV8871 R VM (100 µF) ── motor R
                                             ├── LM2596 #1 -> 5.0 V ── ESP32 VIN, HC-SR04, TCRT5000
                                             ├── LM2596 #2 -> 5.5 V ── MG90S x3 (claw, claw lift, holder)
                                             └── LM2596 #3 -> 6.0 V ── TD-8120MG
All grounds common (star point at battery minus).
Encoders: VCC 3.3 V from ESP32 so A/B swing 3.3 V.
```

- Rail #2: 3x MG90S stall ~2.1 A, inside LM2596 range with a heatsink.
  470 µF on the rail.
- Rail #3: TD-8120MG stall ~2.5 A, close to the LM2596 real limit. 1000 µF
  on the rail, heatsink on the module. Servo is rated 4.8–6.6 V; 6.0 V gives
  torque with margin. MG90S max is 6 V, so rail #2 stays at 5.5 V.
- Set every LM2596 voltage with a meter **before** connecting loads.
- Servo rails are separated from the logic rail, so servo stalls cannot
  brown out the ESP32. Signal grounds still join at the star point.
- TCRT5000 DO at 5 V: per eye 10 k series + 15 k to GND. The library reads
  the eyes with `analogRead` and calibrates a per-eye threshold, so a
  ~2–3 V high level is enough. Check with a meter: high <= 3.3 V.
- HC-SR04 ECHO: 1 k series, 2 k to GND.
- DRV8871: 100 µF+ at each VM pin. Leave the module ILIM resistor stock
  (~2 A limit).

## 5. Build environment (blocker)

`Windify_SRCKit_Controller.cpp` fails the build unless:
- Arduino core is exactly **3.1.3**, and
- `CONFIG_BT_HID_HOST_ENABLED` is set (not in the stock core).

Neither is installed here (PIO core 2.0.17, Arduino IDE core 3.3.8).

Decision: new PIO project on pioarduino 53.03.13 (= Arduino 3.1.3) with
`custom_sdkconfig`, Bluetooth Classic only (BLE disabled, saves ~30 KB RAM):

```ini
platform = https://github.com/pioarduino/platform-espressif32/releases/download/53.03.13/platform-espressif32.zip
board = esp32dev
framework = arduino
board_build.partitions = huge_app.csv
custom_sdkconfig =        (see platformio.ini for the final list: BLE Mesh also off)
    CONFIG_BT_ENABLED=y
    CONFIG_BT_CLASSIC_ENABLED=y
    CONFIG_BT_HID_ENABLED=y
    CONFIG_BT_HID_HOST_ENABLED=y
    CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY=y
    CONFIG_BTDM_CTRL_MODE_BTDM=n
    CONFIG_BT_BLE_ENABLED=n
lib_deps = symlink://../../Windify_SRCKit_{Core,Encoder,LineSensor,MHSensor,Servo180,Controller}
```

First build is slow (IDF lib rebuild). Step 1 of bring-up proves the
config: if HID host still fails to compile, stop and revisit before coding
the rest.

## 6. Firmware architecture

Single Arduino loop on core 1; Bluetooth stack runs on core 0.
`windifySrcKitTick()` drives the library polls (controller, HC-SR04).

| Job | Period | Work |
|---|---|---|
| tick | every loop | library polls, servo slew step |
| control | 5 ms | mode state machine, drive mix or line PID, motor outputs |
| line sensor | 2 ms | library sampling inside the tick |
| ultrasonic | 65 ms | library trigger, ISR echo capture |
| telemetry | 200 ms | serial status line (optional) |
| watchdog | 2 s | `esp_task_wdt` on the loop task |

Source layout (`firmware/ps4_line_car/src/`):

| File | Content |
|---|---|
| `config.h` | every tunable: speeds, gains, servo angles/limits, thresholds, inverts |
| `main.cpp` | setup, loop scheduler, watchdog, failsafe |
| `drive.cpp/.h` | arcade mix, speed caps, ramp, obstacle guard |
| `line_follow.cpp/.h` | calibration spin, PID follower, lost-line recovery |
| `actuators.cpp/.h` | 4 servos with non-blocking slew, gun fire sequence |
| `input.cpp/.h` | DS4 -> intents (`DriveCmd`, `ActuatorCmd`, mode events) |

### Modes

```
          Options                     Options / Square / stick moved
 MANUAL ───────────> LINE_FOLLOW ─────────────────────────────> MANUAL
   │   Share (stopped)    │ line lost > 1.5 s / obstacle / finish bar
   ├──────────> CALIBRATE ┘──> MANUAL (brake)
   │   (spin in place ~2 s, then MANUAL)
 any mode: controller disconnect -> FAILSAFE (brake, servos hold) -> MANUAL on reconnect
```

Servos work in every mode (pick up / shoot while line following is allowed).

### Safety / failsafe

- DS4 disconnected -> both motors brake within one 5 ms tick, line follow
  aborts, gun sequence aborts to safe angle.
- Gun needs two hands: L1 held (arm) + R1 press. One shot per press.
  Sequence: 500 µs -> 2500 µs, hold 500 ms (full 180° sweep at ~0.16 s/60°
  needs ~0.5 s), back to 500 µs, cooldown 1.2 s before next shot.
- Obstacle guard: forward drive scales down below 30 cm, stops below 12 cm
  (reverse always allowed). Line follow stops for an obstacle and resumes
  when it clears. L3 toggles the guard.
- HC-SR04 timeout (-1) = "no obstacle" (sensor sees nothing in range).
- Watchdog resets the board if the loop hangs > 2 s.
- Boot: servos start at home pulse, motors coast until the DS4 connects.

## 7. Controller mapping (DualShock 4)

| Input | Action |
|---|---|
| Left stick Y | throttle (arcade) |
| Left stick X | turn (arcade) |
| R2 hold | boost: speed cap 100 % (default 60 %) |
| L2 hold | precision: speed cap 30 % |
| Right stick Y | claw lift, proportional rate (up/down) |
| D-pad left / right | claw close / open, held = continuous |
| Circle | claw toggle full open / closed |
| Triangle | ball holder up (dump) |
| Cross | ball holder down (load) |
| L1 hold + R1 | fire gun (500 µs -> 2500 µs, hold 500 ms, back to 500 µs) |
| D-pad up / down | line follow base speed +5 % / -5 % |
| Options | start / stop line follow |
| Share | calibrate line sensor (MANUAL, stopped only) |
| Square | emergency stop: brake, exit line follow |
| L3 | toggle obstacle guard |
| R3 | home all servos |

Notes: the library exposes L2/R2 as buttons only (no analog trigger), and
no lightbar/rumble output, so status feedback is the onboard LED + serial.
Pairing: hold SHARE + PS on the DS4 on first use.

## 8. Control details

- **Drive**: arcade mix `L = T + k·S`, `R = T − k·S`, normalised, then cap,
  then slew limit (~400 %/s) to protect gearboxes and the pack.
  Duty mode (`windifySrcKitMotorSetSpeed`), 12 V motors on 3S, max duty 100 %.
- **Motor config**: `maxRpm = 130`, 44 counts per motor rev, gear ratio from
  the library default (1:30). Verify on the bench: turn a wheel 10 revs by
  hand, expect `10 x 44 x ratio` counts; fix `gearRatio` in `config.h` if off.
- **Encoders**: RPM + odometry in telemetry. Phase 2: per-wheel speed PID
  (`WindifySrcKitPid`) so the car drives straight in MANUAL.
- **Line follow**: port the tuned follower from `firmware/line_follower`
  (position PID on `windifySrcKitLineSensorPosition()`, corner slowdown,
  lost-line search toward last side, full-bar finish detection).
  Start values: KP 18, KD 6, base 40 %. Digital eyes give stepped positions,
  so expect a lower KP than the analog car.
- **Servos**: per-servo `setLimits` for mechanical end stops, slew rate
  per servo (claw 180 °/s, lifts 120 °/s, gun instant).
  Gun rest 500 µs / fire 2500 µs in `config.h` (full library range, no
  `setLimits` clamp on the gun).

## 9. Resource estimate

| Resource | Estimate |
|---|---|
| Flash | 880 KB measured -> `huge_app.csv` (3 MB app) |
| RAM | 33.7 KB static measured; the BT stack allocates its heap at start. No app heap use after setup |
| Current, idle | ESP32 + BT ~130 mA, sensors ~60 mA at 5 V |
| Current, peak | motors 2x ~1.5 A at 12 V, MG90S rail ~2.1 A, gun rail ~2.5 A. Battery peak ~6 A -> 7.5 A fuse |

## 10. Bring-up order

0. Set the 3 LM2596 outputs (5.0 / 5.5 / 6.0 V) unloaded.
1. Build env + DS4 pair, print buttons/sticks on serial.
2. Motors on stand: direction + `INVERT_*`, encoder sign.
3. Servos one at a time: find limits, set rest/fire/open/close angles.
4. HC-SR04 reading on serial.
5. Line sensor: raw stream, divider check, calibration.
6. Line follow tuning on track.
7. Phase 2: wheel speed PID, telemetry polish.

## 11. Decisions (rev 2)

| # | Question | Answer |
|---|---|---|
| 1 | Board | NodeMCU ESP32 prototype, RC_Car pin map, two drive wheels. KiCad deferred |
| 2 | Line eyes | 5 |
| 3 | Motor | JGA25-370 12 V 130 RPM |
| 4 | Gun | 500 µs rest, 2500 µs fire |
| 5 | Power | 3x LM2596: logic / 3x MG90S / TD-8120MG |
| 6 | Build | new PIO project, Bluetooth Classic only |

## 12. Implementation notes

- Core allows 4 extra input polls; Encoder, LineSensor, HC-SR04 and
  Controller use all 4. A fifth polling library needs a Core change.
- The controller's `pressed` mask only covers the latest Bluetooth report,
  so the firmware detects presses from the `held` mask each control step.
- No BOOT-button fallback: without the DS4 the car must not move.
