/*
 * Fetchr cam bridge, standalone copy.
 *
 * The ground ESP32 should run fetchr_espnow_sender instead. That sketch
 * sends the claw commands and forwards this camera line on the same chip.
 * Flashing this file by itself removes the claw radio.
 *
 * The cam XMC writes blob lines to a Bluetooth module at 38400.
 * This board receives that stream and forwards each byte to the
 * ground XMC. It does not parse the numbers.
 *
 *   ESP32 TX2 GPIO 17  ->  ground XMC P2.15 (Arduino D0, UART RX)
 *   GND                ->  ground XMC GND
 *
 * GPIO 16 is RX2. This sketch does not read it.
 *
 * Classic Bluetooth name of the cam module is CAM_BT_NAME.
 * The cam module is an HC-06. Factory name is "HC-06".
 */

#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled. Select a classic-BT ESP32 board.
#endif

static const char *CAM_BT_NAME = "HC-06";
static const int LINK_RX = 16;
static const int LINK_TX = 17;
static const uint32_t LINK_BAUD = 38400;

static BluetoothSerial SerialBT;

static void connect_cam(void)
{
    Serial.printf("connecting to %s\n", CAM_BT_NAME);
    if (SerialBT.connect(CAM_BT_NAME)) {
        Serial.println("cam bluetooth connected");
    } else {
        Serial.println("cam bluetooth not found");
    }
}

void setup()
{
    Serial.begin(115200);
    Serial2.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
    SerialBT.begin("FetchrGround", true);
    connect_cam();
}

void loop()
{
    if (!SerialBT.connected()) {
        delay(1000);
        connect_cam();
        return;
    }
    while (SerialBT.available() > 0) {
        Serial2.write(SerialBT.read());
    }
}
