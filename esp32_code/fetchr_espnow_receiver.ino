/*
 * Fetchr ESP-NOW claw link - RECEIVER (ESP32 #2, on the platform, wired to XMC #2 / claw)
 * -------------------------------------------------------------------------------------
 * Receives the 1-byte claw state from ESP32 #1 and sets its 4 output pins to
 * match, which XMC #2 reads on P5.0-P5.3. Neither XMC's code changes.
 *
 *   bit  signal   ESP32 #2 pin -> XMC #2 pin
 *   0    AUTO     D25          -> P5.0
 *   1    RELEASE  D26          -> P5.1
 *   2    CLOSE    D27          -> P5.2
 *   3    OPEN     D33          -> P5.3
 *   GND  -------------------- GND  (required)
 *   (Match these to the pins fetchr_claw actually reads for each signal.)
 *
 * SAFETY TIMEOUT: no packet for 200 ms (out of range, sender off) -> all 4
 * outputs go to 0, so the claw stops instead of acting on a stale command.
 * Blue LED (D2): on = receiving.
 *
 * Board: ELEGOO ESP32 (ESP-WROOM-32) -> Arduino IDE board "ESP32 Dev Module".
 * Power: battery 5 V or XMC #2's 5V pin into VIN (+ GND), or USB. No extra libraries.
 */

#include <WiFi.h>
#include <esp_now.h>

static const int OUT_PINS[4] = {25, 26, 27, 33};  // bit 0..3: AUTO, RELEASE, CLOSE, OPEN
static const int LED_PIN = 2;
static const uint32_t TIMEOUT_MS = 200;

static volatile uint8_t  rx_state = 0;
static volatile uint32_t last_rx  = 0;
static volatile bool     got_new  = false;
static uint8_t cur_state = 0;
static bool    linked    = false;

static void apply(uint8_t s)
{
    for (int i = 0; i < 4; i++) digitalWrite(OUT_PINS[i], ((s >> i) & 1) ? HIGH : LOW);
    if (s != cur_state) {
        Serial.printf("[receiver] state %d  AUTO=%d RELEASE=%d CLOSE=%d OPEN=%d\n",
                      s, s & 1, (s >> 1) & 1, (s >> 2) & 1, (s >> 3) & 1);
    }
    cur_state = s;
}

static void handle_packet(const uint8_t *data, int len)
{
    if (len != 1 || data[0] > 15) return;   // ignore anything that isn't our 1-byte state
    rx_state = data[0];
    last_rx  = millis();
    got_new  = true;
}

// the receive callback's signature changed in ESP32 Arduino core 3.x
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    handle_packet(data, len);
}
#else
static void on_recv(const uint8_t *mac, const uint8_t *data, int len)
{
    (void)mac;
    handle_packet(data, len);
}
#endif

void setup()
{
    Serial.begin(115200);
    for (int i = 0; i < 4; i++) {
        pinMode(OUT_PINS[i], OUTPUT);
        digitalWrite(OUT_PINS[i], LOW);     // all 0 until packets arrive
    }
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    WiFi.mode(WIFI_STA);
    if (esp_now_init() != ESP_OK) {
        Serial.println("[receiver] ESP-NOW init failed");
        return;
    }
    esp_now_register_recv_cb(on_recv);
    Serial.print("[receiver] ready, my MAC ");
    Serial.println(WiFi.macAddress());
}

void loop()
{
    if (got_new) {
        got_new = false;
        apply(rx_state);
        if (!linked) {
            linked = true;
            Serial.println("[receiver] receiving");
        }
    }
    if (linked && (int32_t)(millis() - last_rx) > (int32_t)TIMEOUT_MS) {
        linked = false;
        apply(0);                            // safety timeout: everything off
        Serial.println("[receiver] no packets for 200 ms -> all outputs 0");
    }
    digitalWrite(LED_PIN, linked ? HIGH : LOW);
    delay(1);
}
