/*
 * Fetchr ESP-NOW claw link - SENDER (ESP32 #1, next to the gantry XMC)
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
 */
#include <WiFi.h>
#include <esp_now.h>

static const int IN_PINS[4] = {25, 26, 27, 33};
static const int STICK_RX = 32;
static const int STICK_TX_UNUSED = 16;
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
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    Serial.print("[sender] ready, my MAC ");
    Serial.println(WiFi.macAddress());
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
