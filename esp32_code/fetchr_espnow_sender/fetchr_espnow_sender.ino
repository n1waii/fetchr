/*
 *
 *   bit  signal   XMC #1 pin  -> ESP32 #1 pin   meaning
 *   0    AUTO     P5.6        -> D25            1 = auto mode (R3 toggled on)
 *   1    RELEASE  P5.7        -> D26            1 = L3 held
 *   2    CLOSE    P1.14       -> D27            1 = R1 held, close the claw
 *   3    OPEN     P2.13       -> D33            1 = R2 held, open the claw
 *   GND  -------------------- GND  (required)
*/
#include <WiFi.h>
#include <esp_now.h>

static const int IN_PINS[4] = {25, 26, 27, 33};   // bit 0..3: AUTO, RELEASE, CLOSE, OPEN
static const int LED_PIN = 2;                     // blinks on each change
static const uint32_t SEND_EVERY_MS = 20;

// Broadcast: no MAC addresses to copy. ESP32 #2 ignores anything that isn't 1 byte 0..15.
static uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static uint8_t  last_state = 0xFF;
static uint32_t last_send  = 0;

static uint8_t read_pins()
{
    uint8_t s = 0;
    for (int i = 0; i < 4; i++) {
        if (digitalRead(IN_PINS[i]) == HIGH) s |= (uint8_t)(1u << i);
    }
    return s;
}

void setup()
{
    Serial.begin(115200);
    for (int i = 0; i < 4; i++) pinMode(IN_PINS[i], INPUT_PULLDOWN);   // unplugged = 0
    pinMode(LED_PIN, OUTPUT);

    WiFi.mode(WIFI_STA);                 // ESP-NOW runs on the Wi-Fi radio, no network needed
    if (esp_now_init() != ESP_OK) {
        Serial.println("[sender] ESP-NOW init failed");
        return;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST, 6);
    peer.channel = 0;                    // current channel (both boards default to the same one)
    peer.encrypt = false;
    esp_now_add_peer(&peer);

    Serial.print("[sender] ready, my MAC ");
    Serial.println(WiFi.macAddress());
}

void loop()
{
    uint8_t s = read_pins();
    if (s != last_state || millis() - last_send >= SEND_EVERY_MS) {
        esp_now_send(BROADCAST, &s, 1);
        if (s != last_state) {
            Serial.printf("[sender] state %d  AUTO=%d RELEASE=%d CLOSE=%d OPEN=%d\n",
                          s, s & 1, (s >> 1) & 1, (s >> 2) & 1, (s >> 3) & 1);
            digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        }
        last_state = s;
        last_send = millis();
    }
    delay(1);
}
