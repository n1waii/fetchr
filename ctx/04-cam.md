# Cam link

The Pixy sits on its own XMC, not the gantry. Firmware is `src/cam`. I2C is bit-banged: SCL P5.6, SDA P5.7, address `0x01`, command `0x50 + signature`. Those pin numbers are the claw AUTO and RELEASE wires on the gantry. They are a different chip here.

USB debug is 115200. Type `c` to run the 4-corner calibration. The homography is a 20 in square, camera height 99.06 cm, object height 10.5 cm. Paste the three printed lines into `src/cam/pixy.c` (`CAL_SAVED`, `CAL_PX`, `CAL_PY`) to keep it across reset. `pick` does not need that calibration. It uses pixel centers.

## Bluetooth line

`Serial1` in `pixy_cam.ino` is this UART: 38400 8N1, TX P2.14 (Arduino D1), RX P2.15 (Arduino D0). Change `BT_TX_*` and `BT_RX_*` in `src/cam/board.h` if the module is on other pins.

About every 100 ms the cam board sends one line, signatures 1 through 7:

```
$1,<seen>,<px>,<py>,<x10>,<y10>,2,<seen>,<px>,<py>,<x10>,<y10>,...\n
```

`seen` is 1 when that color is in frame. `px,py` are the blob center. `x10,y10` are tenths of an inch in the camera floor frame, or 0 when the homography is not valid. A missing color is `0,0,0,0,0`.

The ground ESP32 sketch `esp32_code/fetchr_espnow_sender` receives that Bluetooth stream (classic name `HC-06`) and writes the bytes onward at 38400 on Serial2. TX2 is GPIO 17. Wire TX2 to ground XMC P2.15 (Arduino D0, the RX pin on the CNC header) and share GND. The ground UART is USIC1_CH0, DX0C. P5.5 stays the stick-byte TX. The same chip still sends the claw wires over ESP-NOW. `esp32_code/cam_bridge` is the camera forward by itself.

`cam` on the ground CLI prints the newest line. A line older than 500 ms is stale, and `pick` will not start.

## Pick

`pick` runs on the ground board. Signature 1 is the green block (`cam block`), signature 2 is the pink bin (`cam bin`), and signature 3 is the blue claw (`cam claw`). The three must differ. The first line that sees the block saves that pixel for the rest of the pick, and the bin is saved the same way. The claw is read again on every step. When a line drops the claw, the next pixel is the last one plus the step just commanded, using the inverse of `cam gain`. A later sighting replaces that estimate. Drivers must already be enabled.

Horizontal steps do not call `xyz`. Each step is the two bench cable commands from `02-motion.md`, X-pulley then A-pulley. Pixel error is the target center minus the claw center. `cam gain` turns that into millimeters (defaults -0.15, 0, 0, -0.15). The signs are negative because a positive pixel error walked the load away from the blob. One step is clamped to 4 mm. Each alignment has its own 80 mm and 40 step budget. It stops when the distance between the centers is at most `cam tol` pixels (default 4). The claw center in that test is the mean of the last five real sightings. The last camera line is used even when `cam` would show an age over 500 ms. A line that drops the claw still steps from the estimated pixel. The pick stops if the claw was never seen for ten lines, if no line arrives for about 1.5 s, or on `s`. An align line ending in `est` used the estimate. A step smaller than one pulse while the centers are still outside that distance stops and prints the too-small message.

The block aim keeps the direction the claw is already moving, then goes 5 cm farther on x and 5 cm farther on y. The pink bin does the same with 8 cm on x and 8 cm on y. `cam off <x_in> <y_in>` can still add a fixed floor-inch shift; the default is 0. Floor +x is toward A, about 5 image pixels per inch. The sequence is: line the claw up on that aim point, hold OPEN and `xyz` down until 7 mm under z=0, hold CLOSE, `xyz` back up to 1 cm above the height where the descent started, line the claw up on the pink aim, hold OPEN, rise `clear` mm (default 10). The `zero` command is the close height, and the grab stops 7 mm under that spot. Stick moves and `in` / `out` change tracked z, so a raise after `zero` is still above that spot when the drop starts. OPEN stays high for the whole descent, and for whatever is left of the open hold if the descent is shorter. Holding OPEN leaves a claw that is already open where it is. `cam drop` still stores a millimeter offset. `pick` leaves that offset alone. `claw release` pulses the L3 wire for a manual test. Open and close holds default to 1400 ms, about one full stroke. The ESP-NOW link repeats about every 20 ms, so it sees that pulse.

`cam step <du> <dv>` takes one level step from a fake pixel error. Use it to set the gain signs before a real pick.

Horizontal align steps do not update the stored pose. The drop, the lift, and the clear do, because they are `xyz` moves.
