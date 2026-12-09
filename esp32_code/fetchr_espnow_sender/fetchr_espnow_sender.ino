/*
 * Fetchr ESP-NOW claw link - SENDER (ESP32 #1, next to the gantry XMC)
 *
 * Arduino IDE: board "ESP32 Dev Module", Partition Scheme
 * "Huge APP (3MB No OTA/1MB SPIFFS)". The default scheme is too small
 * once Bluetooth is included.
 *
 *   bit  signal   XMC pin   -> ESP32 pin   meaning
 *   0    AUTO     P5.6      -> D25         1 = auto mode (R3 toggled on)
 *   1    RELEASE  P5.7      -> D26         1 = L3 held
 *   2    CLOSE    P1.14     -> D27         1 = R1 held, close the claw
 *   3    OPEN     P2.13     -> D33         1 = R2 held, open the claw
 *   GND  -------------------- GND          (required)
 *
 * Stick bytes ride a separate 115200 8N1 wire:
 *   XMC P5.5 -> GPIO 32
 * Frame: 0xA5, lx, ly, ry, (lx ^ ly ^ ry)
 * If that wire is quiet, sticks are sent as center (128).
 * The four button wires above are still what set the button bits.
 *
 * ESP-NOW payload is 4 bytes: buttons, lx, ly, ry.
 * Broadcast. The receiver ignores anything that isn't those 4 bytes.
 *
 * The same chip forwards the Pixy line. Classic Bluetooth name HC-06,
 * then UART2 TX (GPIO 17, the pin labeled TX2) to ground XMC P2.15
 * at 38400. GND is shared. The claw send keeps running while Bluetooth
 * looks for the camera module.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled. Select a classic-BT ESP32 board.
#endif

static const int IN_PINS[4] = {25, 26, 27, 33};
static const int STICK_RX = 32;
static const int STICK_TX_UNUSED = 16;
static const int CAM_TX = 17;
static const int CAM_RX_UNUSED = 4;
static const uint32_t CAM_BAUD = 38400;
static const char *CAM_BT_NAME = "HC-06";
static BluetoothSerial SerialBT;
static const int LED_PIN = 2;
static const uint32_t SEND_EVERY_MS = 20;
static const uint32_t STICK_FRESH_MS = 100;
static const uint32_t STICK_BAUD = 115200;
static const uint8_t STICK_CENTER = 128;

static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static uint8_t last_sent[4] = {0xFF, 0, 0, 0};
static uint32_t last_send = 0;

static uint8_t stick_lx = STICK_CENTER;
static uint8_t stick_ly = STICK_CENTER;
static uint8_t stick_ry = STICK_CENTER;
static uint32_t stick_at = 0;
static bool stick_fresh = false;

enum Parse {
    WAIT_SYNC = 0,
    GOT_LX,
    GOT_LY,
    GOT_RY
};

static Parse parse = WAIT_SYNC;
static uint8_t got_lx = 0;
static uint8_t got_ly = 0;
static uint8_t got_ry = 0;

static uint8_t read_pins()
{
    uint8_t s = 0;
    for (int i = 0; i < 4; i++) {
        if (digitalRead(IN_PINS[i]) == HIGH) s |= (uint8_t)(1u << i);
    }
    return s;
}

static void accept_sticks(uint8_t lx, uint8_t ly, uint8_t ry)
{
    stick_lx = lx;
    stick_ly = ly;
    stick_ry = ry;
    stick_at = millis();
    stick_fresh = true;
}

static void poll_stick_uart()
{
    while (Serial1.available() > 0) {
        uint8_t b = (uint8_t)Serial1.read();
        if (parse == WAIT_SYNC) {
            if (b == 0xA5) parse = GOT_LX;
            continue;
        }
        if (parse == GOT_LX) {
            got_lx = b;
            parse = GOT_LY;
            continue;
        }
        if (parse == GOT_LY) {
            got_ly = b;
            parse = GOT_RY;
            continue;
        }
        if (((uint8_t)(got_lx ^ got_ly ^ got_ry)) == b) {
            accept_sticks(got_lx, got_ly, got_ry);
        }
        parse = WAIT_SYNC;
    }
    if (stick_fresh && (int32_t)(millis() - stick_at) > (int32_t)STICK_FRESH_MS) {
        stick_fresh = false;
        stick_lx = STICK_CENTER;
        stick_ly = STICK_CENTER;
        stick_ry = STICK_CENTER;
    }
}

static void cam_task(void *arg)
{
    BTAddress chosen;
    bool have;

    (void)arg;
    Serial2.begin(CAM_BAUD, SERIAL_8N1, CAM_RX_UNUSED, CAM_TX);
    Serial.println("cam task started");
    if (!SerialBT.begin("FetchrGround", true)) {
        Serial.println("bluetooth radio did not start");
    }
    SerialBT.setPin("1234", 4);
    for (;;) {
        int i;

        if (SerialBT.connected()) {
            while (SerialBT.available() > 0) {
                Serial2.write(SerialBT.read());
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        Serial.printf("looking for %s\n", CAM_BT_NAME);
        have = false;
        BTScanResults *scan = SerialBT.discover(8 * 1280);
        if (scan == nullptr || scan->getCount() == 0) {
            Serial.println("no bluetooth devices in range");
        } else {
            for (i = 0; i < scan->getCount(); i++) {
                BTAdvertisedDevice *dev = scan->getDevice(i);
                std::string name;

                if (dev == nullptr || !dev->haveName()) {
                    continue;
                }
                name = dev->getName();
                Serial.printf("found %s\n", name.c_str());
                if (!have && strcasecmp(name.c_str(), CAM_BT_NAME) == 0) {
                    chosen = dev->getAddress();
                    have = true;
                }
            }
        }
        if (have && SerialBT.connect(chosen)) {
            Serial.println("cam bluetooth connected");
            continue;
        }
        if (have) {
            Serial.printf("found %s but connect failed\n", CAM_BT_NAME);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(STICK_BAUD, SERIAL_8N1, STICK_RX, STICK_TX_UNUSED);
    for (int i = 0; i < 4; i++) pinMode(IN_PINS[i], INPUT_PULLDOWN);
    pinMode(LED_PIN, OUTPUT);

    WiFi.mode(WIFI_STA);
    if (esp_now_init() != ESP_OK) {
        Serial.println("[sender] ESP-NOW init failed");
        return;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    Serial.print("[sender] ready, my MAC ");
    Serial.println(WiFi.macAddress());
    if (xTaskCreate(cam_task, "cam", 20480, NULL, 1, NULL) != pdPASS) {
        Serial.println("cam task did not start");
    }
}

void loop()
{
    uint8_t pkt[4];
    bool changed;

    poll_stick_uart();
    pkt[0] = read_pins();
    pkt[1] = stick_fresh ? stick_lx : STICK_CENTER;
    pkt[2] = stick_fresh ? stick_ly : STICK_CENTER;
    pkt[3] = stick_fresh ? stick_ry : STICK_CENTER;

    changed = (pkt[0] != last_sent[0]) || (pkt[1] != last_sent[1]) ||
              (pkt[2] != last_sent[2]) || (pkt[3] != last_sent[3]);
    if (changed || millis() - last_send >= SEND_EVERY_MS) {
        esp_now_send(BROADCAST, pkt, sizeof(pkt));
        if (pkt[0] != last_sent[0]) {
            Serial.printf("[sender] state %d  AUTO=%d RELEASE=%d CLOSE=%d OPEN=%d  lx=%u ly=%u ry=%u\n",
                          pkt[0], pkt[0] & 1, (pkt[0] >> 1) & 1, (pkt[0] >> 2) & 1, (pkt[0] >> 3) & 1,
                          pkt[1], pkt[2], pkt[3]);
            digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        }
        memcpy(last_sent, pkt, sizeof(pkt));
        last_send = millis();
    }
    delay(1);
}
