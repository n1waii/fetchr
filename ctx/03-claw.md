# Claw link

The PlayStation controller talks to the gantry XMC. The XMC jogs the steppers and drives four claw wires. ESP32 #1 sits by the gantry and sends those wires, plus stick bytes, to ESP32 #2 on the load. The link is ESP-NOW, not Bluetooth pairing.

USB CLI still runs. `main` calls `cam_link_poll()`, then `cli_poll()`, then `ps2_poll()`. A typed move blocks until the steps finish. The sticks are not read during that move. The cam link is drained from the abort check during a move, so a pick still sees fresh blob lines.

Stick motion does not change the stored pose.

## Controller wires

| Signal | XMC pin |
| --- | --- |
| PS2 clock | P5.2 |
| PS2 attention | P5.3 |
| PS2 command | P5.4 |
| PS2 data | P1.15, input pull-up |

Left stick X is sideways. Left stick Y is forward. The code inverts left Y. Right stick Y is vertical only. The code inverts right Y. Right stick X is ignored. Center is 128. The dead zone is 30. Poll period is 30 ms. Speed runs from 30 to 500 steps per second, so a full stick matches a pick step. A positive stick command winds the cable in, using the reel level in `01-motors.md`.

Ten bad reads stop the steps, drive the four claw pins low, and try analog mode again. The drivers stay enabled. A lost controller does not call `dis`.

## Claw buttons

| Bit | Name | Button | XMC pin | ESP32 #1 | ESP32 #2 | Load XMC pin |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | AUTO | R3 toggles | P5.6 | D25 | D25 | P5.0 |
| 1 | RELEASE | L3 held | P5.7 | D26 | D26 | P5.1 |
| 2 | CLOSE | R1 held | P1.14 | D27 | D27 | P5.2 |
| 3 | OPEN | R2 held | P2.13 | D33 | D33 | P5.3 |

Share GND from the gantry XMC to ESP32 #1, and from ESP32 #2 to the load. Claw outputs boot low.

## Stick bytes

The four button wires cannot carry the stick values. One more wire does. XMC P5.5 sends 115200 8N1 into ESP32 #1 GPIO 32. ESP32 GPIO 16 is the unused TX pin. Leave it open. The camera line leaves this same ESP32 on GPIO 17 (TX2) toward ground XMC P2.15. See `04-cam.md`.

Frame: `0xA5`, raw `lx`, raw `ly`, raw `ry`, checksum `lx XOR ly XOR ry`. The bytes are controller counts, not the inverted jog values. If the wire is quiet for 100 ms, the sender uses 128 for each stick. The button bits still come from D25, D26, D27, and D33.

ESP-NOW payload is 4 bytes: `buttons`, `lx`, `ly`, `ry`. Address is the broadcast address `FF:FF:FF:FF:FF:FF`. The sender repeats about every 20 ms. The receiver rejects a packet whose length is not 4 or whose button byte is above 15. No packet for 200 ms clears the buttons and sets the sticks to 128. LED D2 on the receiver is on while packets arrive.

The receiver stores `lx`, `ly`, and `ry`. It does not drive a second set of steppers from those bytes.

## Suspended XMC

The load has its own XMC. Firmware is `src/suspended`. `./flash suspended` programs this board. It does not move the gantry cables, and it does not talk to the Pixy. The only Pixy is on the cam XMC. That board sends blob lines out its Bluetooth module. The ground ESP32 forwards them to the ground XMC. The ground XMC decides when the claw opens or closes, and the ESP-NOW link carries that as wire levels.

ESP32 #2 drives the four wires onto P5.0 AUTO, P5.1 RELEASE, P5.2 CLOSE, and P5.3 OPEN. Those inputs are pull-downs. The servo bus is bit-banged at 115200 on P1.14, idle high. Open is position 20. Closed is position 720. 0% is open and 100% is closed.

USB is 115200. The loop is 40 ms. A status line prints about every 250 ms.

Holding CLOSE moves the servo toward closed by 3% each loop. Holding OPEN or RELEASE moves it toward open the same way. A packet goes out when the position has changed by at least 1%, with a 120 ms move time. AUTO is printed and does not move the servo.

A ground `pick` pulse is the same wires. CLOSE has to stay high for about 1.4 s to travel from open to closed, because the claw moves 3% every 40 ms. `cam hold` sets that pulse length.
