# Line follower firmware

ESP32 line following car built on the Windify SRC Kit libraries of this
repository (linked in place, see `platformio.ini`).

Hardware: ESP32-WROOM-32 DevKit, 2x DRV8871, 2x 6 V TT motor (65 mm wheels,
150 mm track), 2x HC-020K encoder, 5 eye TCRT5000 module (analog), 3S 18650
pack with an LM2596 set to 5 V. Wiring is listed at the top of `src/main.cpp`.

## Build and flash

```sh
cd firmware/line_follower
pio run -t upload        # build and flash
pio device monitor       # serial console, 115200 baud
```

The first build downloads the pioarduino platform (Arduino core 3.x).

## Controls

| Input | Action |
|---|---|
| BOOT button | idle: calibrate, ready: go, running: stop |
| Serial or app UART `c` / `g` / `s` / `r` | calibrate / go / stop / toggle raw eye stream |
| Bluefruit LE Connect, Control Pad 1 / 2 / 3 / 4 | calibrate / go / stop / raw stream |
| Control Pad arrows (hold) | drive by hand, overrides line following |

Bluetooth is optional: set `-D ENABLE_BLUEFRUIT=0` in `platformio.ini` to
build without it. The car advertises as `SRCKit-Car` and stops when the app
disconnects.

## First run

1. Wheels off the ground. Send `r` and pass a black line under each eye:
   readings must change in order, outer left to outer right.
2. Send `g` after calibrating with the wheels in the air: if a wheel turns
   backwards, set `INVERT_LEFT_MOTOR` / `INVERT_RIGHT_MOTOR`.
3. Calibrate on the track with the centre eye on the line, then go.
4. Tune: `KD = 0`, raise `KP` until a slight wobble, raise `KD` to damp it,
   raise `BASE_SPEED` last.
