# Motors

Four 17HS19-2004S1 steppers. Four A4988 drivers on a Protoneer CNC Shield V3. MS1, MS2, and MS3 are shorted on each driver. Microstep is 1/16. Full step count is 200, so one motor turn is 3200 step pulses.

The step pulse is a GPIO pulse. The code sets the STEP pin high, waits, then sets it low. There is no PWM channel and no hardware timer on STEP. Direction and enable are GPIO levels.

Boot pulse high time and low time are each 1000 µs. One tick is 2 ms. `us` changes both.

## Pins

| Signal | XMC pin | Shield |
| --- | --- | --- |
| X step | P1.0 | D2 |
| X dir | P2.12 | D5 |
| Y step | P1.1 | D3 |
| Y dir | P2.11 | D6 |
| Z step | P1.8 | D4 |
| Z dir | P1.9 | D7 |
| A step | P3.7 | D12 |
| A dir | P3.9 | D13 |
| EN | P1.10 | D8, active low, one wire for all four drivers |

`en` and `dis` always change all four drivers. The shield ties the enable pins together. `en` holds. `dis` releases holding torque and the load drops. Boot drives EN high, so the drivers are off until `en`.

## Reel direction

`reel` is the DIR level that winds that spool in. `in` uses this level. Positive millimeters in `all` and in the motion math use this level. The live check is the boot table in `motor.c`:

| Motor | Reel-in DIR level |
| --- | --- |
| X | 1 |
| Y | 1 |
| Z | 0 |
| A | 0 |

`in` winds the cable in at these levels. Do not invert a motor unless a new `in` test pays the cable out. `reel <motor> 0|1` changes the level in RAM only.

## Scale

Millimeters per step pulse come from an 8000-pulse ruler run. These scales are cable length. Load mass does not change them. Recalibrate a motor only if it misses steps or the string rides onto a new spool layer.

| Motor | mm/pulse | Ruler note |
| --- | --- | --- |
| X | 0.003525 | 61 mm to 32.8 mm over 8000 pulses |
| Y | 0.003425 | same 8000-pulse method |
| Z | 0.003525 | same 8000-pulse method |
| A | 0.003512 | same 8000-pulse method |

`load` grams are a label only. The source default is 505 g (`calib.c`). The boot banner in `main.c` still prints "Load 393 g". That string is stale. The status line `load_g` is the real label.

`emitted` counts step pulses in both directions since boot. It is not net cable length. `dis` lets the spool turn with no pulse, so the count no longer matches the string. A reset clears the count. There is no encoder and no brake.

## Commands that move one motor

`in <motor|all> <mm>` winds cable in. `out` pays cable out. `go` moves one motor by millimeters. `move` sends a raw pulse count. `s` aborts and leaves the drivers holding.

`in`, `out`, `all`, `tilt`, and `twist` do not change the stored pose. `xyz` does.
