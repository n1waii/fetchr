<img src="assets/logo.png" alt="Fetchr" width="50%">

![Autonomous pick and place](assets/pick.gif)

Fetchr is a four cable overhead robot that picks up a block and drops it in a bin on its own. One camera above the frame finds the green block, the blue claw, and the pink bin. The ground board reels all four cables to move the load, and the claw closes, carries the block over, and opens. A PlayStation controller can drive the same cables by hand.

![layout](assets/layout.svg)

[![Watch the Fetchr demo](https://img.youtube.com/vi/VwpmKYFLO7Q/maxresdefault.jpg)](https://youtu.be/VwpmKYFLO7Q)

Team:
Nigam Dahal, Jason Yi, Tanish Dalal.

## Reproduce

Install ModusToolbox 3.9. Install the Arduino IDE and the ESP32 board package.

```
./build ground
./build cam
./build suspended
./flash ground
./flash cam
./flash suspended
```

Hold the load before you flash ground. Reset disables the drivers and the load drops.

Flash `src/ground/fetchr_espnow_sender` on the ESP32 next to the gantry. Flash `src/suspended/fetchr_espnow_receiver` on the ESP32 on the load. Choose the board ESP32 Dev Module and the Huge APP partition.

The USB console is 115200.

```
./cli ground
./cli end
```

On the Pixy, signature 1 is the green block, signature 2 is the pink bin, and signature 3 is the blue claw. Name the Bluetooth module to match CAM_BT_NAME in the sender sketch. The pin is 1234 and the baud is 38400.

On the ground console, type en, zero at the grab height, raise the load, then pick.

## Wires

Share ground between each XMC and the ESP32 beside it.

```
cam P5.6          Pixy SCL
cam P5.7          Pixy SDA
cam P2.14         module RX
cam P2.15         module TX

ground P5.6       ESP32 D25
ground P5.7       ESP32 D26
ground P1.14      ESP32 D27
ground P2.13      ESP32 D33
ground P5.5       ESP32 GPIO 32
ESP32 GPIO 17     ground P2.15

load ESP32 D25    suspended P5.0
load ESP32 D26    suspended P5.1
load ESP32 D27    suspended P5.2
load ESP32 D33    suspended P5.3
suspended P1.14   servo
```

The CNC shield plugs into the ground kit. Step and direction pins are in `src/ground/board.h`.

## Parts

```
assets/top.stl            top
assets/bottom.stl         bottom
assets/top_bracket.stl    top bracket
assets/pulley_wheel.stl   pulley wheel
assets/swivel_holder.stl  swivel holder
assets/spool_5mm.stl      5 mm spool
assets/carrier_hooks.stl  hook plate
assets/block_40mm.stl     40 mm block
assets/drop_bin.stl       drop bin
```
