# Fetchr

Fetchr is a four-cable overhead winch. One XMC4700 Relax Kit drives four steppers. The cables hold a load. The load is the new square platform, about 505 g. A PlayStation controller jogs the winch. Two ESP32 boards carry claw commands to the load.

Three XMC4700 Relax kits share one ModusToolbox project, `src/xmc`. Board sources are `src/ground`, `src/cam`, and `src/suspended`. Code every board uses, including the USB UART and the microsecond delay, is `src/shared`. From the repo root:

- `./build ground` and `./flash ground` — gantry, `src/ground`
- `./build cam` and `./flash cam` — Pixy and the Bluetooth module, `src/cam`
- `./build suspended` and `./flash suspended` — the XMC on the claw, `src/suspended`

The target is `APP_KIT_XMC47_RELAX_V1`. Hold the load before you flash ground. A reset turns the drivers off. The cables pay out and the load drops. After boot, type `en` before any move.

USB debug is 115200 8N1. The CLI prompt is `>`. Type `help`. Press `s` or Ctrl-C during a move to stop the steps. The drivers keep holding.

Do not retarget step or direction pins to the bottom headers X1 and X2. The CNC Shield V3 sits on the top Arduino sockets. Motor A stays on P3.7 and P3.9. Do not move A to P5.0 and P5.1.

`joystick.c` reads an old ADC stick on P14.0. `main` does not call it. Leave it unused.

## What already works

`in`, `out`, and `xyz 0 0 dz` move the load up and down. The load stays level. `+z` is up. Positive cable millimeters wind the spool in.

Straight XY motion tilts. The cables on the far side pay out, go slack, and that side drops. A small `+z` with the slide reels all four cables in and lifts the whole load. It does not remove the tilt. See `02-motion.md`.

## Files in this folder

- `01-motors.md` pins, reel direction, scale, enable
- `02-motion.md` frame, hooks, pose, the XY fault
- `03-claw.md` controller, claw wires, ESP-NOW, suspended XMC
- `04-cam.md` Pixy, Bluetooth line, pick
