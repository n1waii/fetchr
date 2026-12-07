/*
 * Fetchr ESP-NOW claw link - RECEIVER (ESP32 #2, on the platform)
 * ----------------------------------------------------------------
 * Receives 4 bytes from ESP32 #1: buttons, lx, ly, ry.
 * The button bits still drive the same four pins. The stick bytes are kept
 * here for the load. No packet for 200 ms clears the buttons and centers
 * the sticks.
 *
 *   bit  signal   ESP32 #2 pin -> XMC #2 pin
 *   0    AUTO     D25          -> P5.0
 *   1    RELEASE  D26          -> P5.1
 *   2    CLOSE    D27          -> P5.2
 *   3    OPEN     D33          -> P5.3
 *   GND  -------------------- GND  (required)
 *
 * Blue LED (D2): on = receiving.
 * Board: ELEGOO ESP32 (ESP-WROOM-32) -> Arduino IDE board "ESP32 Dev Module".
 */

#include <WiFi.h>
#include <esp_now.h>

static const int OUT_PINS[4] = {25, 26, 27, 33};
static const int LED_PIN = 2;
static const uint32_t TIMEOUT_MS = 200;
static const uint8_t STICK_CENTER = 128;

static volatile uint8_t rx_buttons = 0;
static volatile uint8_t rx_lx = STICK_CENTER;
static volatile uint8_t rx_ly = STICK_CENTER;
static volatile uint8_t rx_ry = STICK_CENTER;
static volatile uint32_t last_rx = 0;
static volatile bool got_new = false;

static uint8_t cur_buttons = 0xFF;
static uint8_t cur_lx = STICK_CENTER;
static uint8_t cur_ly = STICK_CENTER;
static uint8_t cur_ry = STICK_CENTER;
static bool linked = false;

static void apply(uint8_t buttons, uint8_t lx, uint8_t ly, uint8_t ry)
{
    for (int i = 0; i < 4; i++) {
        digitalWrite(OUT_PINS[i], ((buttons >> i) & 1) ? HIGH : LOW);
    }
    if (buttons != cur_buttons ||
        (lx > cur_lx ? lx - cur_lx : cur_lx - lx) >= 8 ||
        (ly > cur_ly ? ly - cur_ly : cur_ly - ly) >= 8 ||
        (ry > cur_ry ? ry - cur_ry : cur_ry - ry) >= 8) {
        Serial.printf("[receiver] state %d  AUTO=%d RELEASE=%d CLOSE=%d OPEN=%d  lx=%u ly=%u ry=%u\n",
                      buttons, buttons & 1, (buttons >> 1) & 1, (buttons >> 2) & 1, (buttons >> 3) & 1,
                      lx, ly, ry);
    }
    cur_buttons = buttons;
    cur_lx = lx;
    cur_ly = ly;
    cur_ry = ry;
}

static void handle_packet(const uint8_t *data, int len)
{
    if (len != 4 || data[0] > 15) return;
    rx_buttons = data[0];
    rx_lx = data[1];
    rx_ly = data[2];
    rx_ry = data[3];
    last_rx = millis();
    got_new = true;
}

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
        digitalWrite(OUT_PINS[i], LOW);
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
        uint8_t buttons;
        uint8_t lx;
        uint8_t ly;
        uint8_t ry;

        got_new = false;
        buttons = rx_buttons;
        lx = rx_lx;
        ly = rx_ly;
        ry = rx_ry;
        apply(buttons, lx, ly, ry);
        if (!linked) {
            linked = true;
            Serial.println("[receiver] receiving");
        }
    }
    if (linked && (int32_t)(millis() - last_rx) > (int32_t)TIMEOUT_MS) {
        linked = false;
        apply(0, STICK_CENTER, STICK_CENTER, STICK_CENTER);
        Serial.println("[receiver] no packets for 200 ms -> buttons 0, sticks center");
    }
    digitalWrite(LED_PIN, linked ? HIGH : LOW);
    delay(1);
}
