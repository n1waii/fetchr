# X-axis calibration

The cables move the carrier in `end-effector-carrier-hooks.stl`. Calibrate against that plate, with the real stack hanging on it.

The serial CLI is already on the XMC. USB debug port, **115200 8N1**. The board echoes what you type, so leave local echo off.

```bash
ls /dev/cu.usbmodem*
screen /dev/cu.usbmodemXXXX 115200
```

Leave `screen` with Ctrl-A, then K. The prompt is `>`. `help` lists every command.

`en` holds the carrier. `dis` releases it and the carrier drops. During a move, `s` stops the pulses and keeps holding.

These four scales are the firmware boot values, along with `load_g=393`. A reset brings them back. They are only lost if a different firmware is programmed.

## Results, 2026-12-05

Load 393 g, 1/16 microstep, 8000 pulses per run, one cable at a time.

| Motor | mm/pulse | Travel over 8000 pulses |
|---|---|---|
| x | 0.003525 | 28.2 mm (ruler 61 to 32.8) |
| y | 0.003425 | 27.4 mm |
| z | 0.003525 | 28.2 mm |
| a | 0.003512 | 28.1 mm |

Travel for y, z, and a is mm/pulse × 8000. Their ruler readings were not written down.

Boot values, so you do not have to type them after a reset:

```text
scale x 0.003525
scale y 0.003425
scale z 0.003525
scale a 0.003512
```

## CNC shield wiring

Put the shield on the top sockets of the XMC, the same way as last time. Do not run step or direction wires to the bottom header. The bottom header in the photo is X1 and X2, and the shield does not use it.

When the shield is seated, its X step pin, X direction pin, and enable pin already touch the chip pins the firmware drives: P1.0, P2.12, and P1.10. Those names are not printed on the bottom.

EN is one pin for every driver socket, so leave Y and Z empty or those motors enable too.

Motor power is the shield's VMOT screw terminal. The VMOT ground screw ties to the shield ground, which is already connected through the stack.

Microstep is three jumpers under the X driver, not wires to the XMC. Short MS1, MS2, and MS3. On an A4988 that is 1/16, and the firmware already uses `micro 16`. On a DRV8825, all three jumpers is 1/32, and 1/16 is only the MS3 jumper.

## Where to measure

Plate size, from the STL, origin at the center of the plate:

| | mm |
|---|---|
| Width (X) | 101.0 (−50.5 to +50.5) |
| Depth (Y) | 66.0 (−33.0 to +33.0) |
| Height (Z) | 21.7 (bottom face at 0) |

The bottom face (z = 0) is the claw side. The four outer corners of that face are the measurement points: (±50.5, ±33.0, 0).

1. Mark one of those four corners with a pen. Use that same corner every time.
2. Fix a ruler or tape to the frame, vertical, beside the carrier. The ruler must not move with the carrier.
3. Sight the marked corner against the ruler. Read millimeters.

Do not measure from a hook, the cable, the claw, or the boards. The hooks reseat in the cable. The XMC, battery, and ESP32 ride on the plate but can shift. The plate corner moves with the cables and does not.

If the claw hides the bottom corner, use the top of the center boss instead. It is the highest point on the part, 21.7 mm above the bottom face, a pad about 26 mm × 6 mm (x −13 to +13, y −6 to 0). Use that same pad before and after.

The hanging stack is **393 g** (carrier, boards, battery, claw). Extra wires are about ±2 g and are not in that number. `load` only records it. Boot already sets `load 393`.

## Steps

`micro` does not change the jumpers. It only tells `turn` how many pulses are one shaft revolution. This procedure uses `move`, which counts real pulses. Power-up is already `micro 16`, matching MS1+MS2+MS3 shorted on an A4988.

1. Hold the load. Default speed is 5 ms high and 5 ms low, about 100 pulses per second. If the motor buzzes or the carrier jumps, it skipped steps. That run is bad. Slow it with a bigger `us` and start over.

Do one motor at a time. Unhook the other three cables so they do not fight the move. The letter is the shield socket: `x`, `y`, `z`, or `a`. Repeat the block below for each letter.

```text
en
us x 1000
```

`status` should show `micro=16` on that motor and `load_g=393`.

2. Find which direction lifts. Read the marked corner, then:

```text
move x 400
```

If the carrier went down:

```text
rev x
move x 400
```

Note `dir=` for that letter. `dir x 0` or `dir x 1` sets it.

3. Measure one long move.

- Read the marked corner. That is the start, in millimeters. Example: `142`.
- Move. `move x 8000` is about 16 seconds at `us x 1000`. Maximum is `move x 50000`. If the cable is about to run out, press `s`.

```text
move x 8000
```

- The board prints `x done pulses=8000`. If you pressed `s`, measure where it actually stopped. `cal` uses that completed count, not the number you typed.
- Read the same corner again. Example: `179`.
- Type the two readings before any other move.

```text
cal x 142 179
```

The board computes `|179 − 142| / 8000` and prints `x mm/pulse=`. Copy the full value. Order of the two readings does not matter.

4. Check it. `rev x` so the next move returns toward the start, then command the distance you just measured (37 mm in the example):

```text
rev x
go x 37
```

Read the corner again. It should land within about 1 mm of the first reading. If it does not, run a longer `move` and `cal` again. The new `cal` replaces the old scale.

`go` moves only in the current direction, and only by a positive number of millimeters. `rev` goes the other way.

## After a reset

```text
micro x 16
us x 1000
load 393
scale x 0.004625
dir x 0
en
```

Repeat `micro`, `us`, `scale`, and `dir` for `y`, `z`, and `a` with each motor's own numbers.

`load 393` is already the boot value. Use the `mm/pulse` and `dir` from your log. The `0.004625` above is only an example.

## Log

| Field | Source |
|---|---|
| `load_g` | 393, the weighed stack. Wires may add about 2 g |
| `micro` | driver jumpers, told to the CLI |
| `us_hi` / `us_lo` | the `us` you settled on |
| `dir` | the value that lifts |
| `start_mm`, `end_mm` | ruler on the marked plate corner |
| `last_pulses` | the `done pulses=` line |
| `mm/pulse` | the status line after `cal` |

```text
date:
load_g:
micro:
us:
dir that lifts:
start_mm:
end_mm:
pulses:
mm/pulse:
check: go ___ mm, measured ___ mm
```

Three runs under the same load: average the three `mm/pulse` numbers and type the average with `scale`.

Run `cal` again if you change the spool, the cable, the microstep jumpers, or the hanging weight.

## Moving all four together

`xyz` moves the carrier. `+z` is up, which reels all four cables in. `in` winds a spool tighter. `out` pays cable out. `all` takes four signed millimeters, in order x y z a: positive winds in, negative pays out.

The tracked position starts at `0 0 0` where the carrier is when you type `zero`. The load is 11 mm along X and 6.5 mm along Y. Pulley bolt centers are 36 mm on the Y–Z side and 45 mm on the X–A side, and the pulley is 67 mm above the hook at zero. Boot value: `frame 36 45 67`.

```text
zero
us all 1000
xyz 0 0 5
```

`xyz 0 0 5` should lift the carrier about 5 mm. The dir level that winds each spool in is `reel`: x=1, y=1, z=0, a=0. If one spool pays out on `in`, set that motor with `reel <letter> 0` or `reel <letter> 1`.

Default corners, named from the shield socket: x is `++` (+X +Y), y is `-+`, z is `--`, a is `+-`. `xyz 10 0 0` should move toward the x and a anchors. If it heads toward a different pair, set the corners, for example `corner x -+`.

`s` still stops the move and keeps holding. `all` does not update the tracked position. Type `zero` again before the next `xyz` if you used `all` or a single-motor `go`.

## Making the plate level

Moving one motor raises one corner and drops the other three, so the plate rocks the other way. Level an entire edge at once.

Set a phone on the plate with the level app open, and line one side of the phone up with one edge of the plate. Fix the side-to-side bubble first, in 1 mm steps:

```text
us all 1000
tilt x 1
```

If that edge gets worse, use `tilt x -1`. When that bubble is centered, fix the other one with `tilt y 1` or `tilt y -1`. If the plate is level but rotated, `twist 1` turns it and `twist -1` turns it back. Then type `zero` before any `xyz` move.

## Commands

| Command | What it does |
|---|---|
| `help` | list commands |
| `status` | enable, dir, micro, pulse time, load, mm/pulse |
| `en` / `dis` | hold / release every driver. `dis` drops the carrier |
| `dir <x\|y\|z\|a> 0\|1` | set that motor's direction |
| `rev <x\|y\|z\|a>` | flip that motor |
| `load <grams>` | record hanging mass. Does not change motion |
| `micro <x\|y\|z\|a\|all> <1\|2\|4\|8\|16>` | record that driver's jumper mode |
| `us <x\|y\|z\|a\|all> <microseconds>` | pulse time. Minimum 5. `all` sets every motor |
| `move <x\|y\|z\|a> <n>` | emit n step pulses, 1 to 50000, then `cal` |
| `turn <x\|y\|z\|a> <revs>` | shaft revolutions: revs × 200 × micro |
| `cal <x\|y\|z\|a> <start_mm> <end_mm>` | that motor's mm/pulse |
| `scale <x\|y\|z\|a> <mm/pulse>` | type a saved scale back in |
| `go <x\|y\|z\|a> <mm>` | move that one motor by millimeters |
| `all <x> <y> <z> <a>` | signed mm. Positive winds that spool in |
| `in <x\|y\|z\|a\|all> <mm>` | wind that cable in |
| `out <x\|y\|z\|a\|all> <mm>` | pay that cable out |
| `xyz <dx> <dy> <dz>` | carrier mm. `+z` is up. Uses all four cables |
| `pos` | tracked position, frame size, corner map |
| `zero` | call the current spot `x=0 y=0 z=0` |
| `frame <width> <depth> <high>` | anchor rectangle in mm |
| `corner <x\|y\|z\|a> <++\|+-\|-+\|-->` | which anchor that motor winds |
| `reel <x\|y\|z\|a> <0\|1>` | dir level that winds that spool in |
| `tilt <x\|y> <mm>` | raise that whole edge. Positive raises the + side |
| `twist <mm>` | turn the plate. The opposite sign turns it back |
| `s` during a move | abort, keep holding |
