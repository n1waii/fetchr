#include "claw.h"
#include "board.h"
#include "lx.h"
#include "uart.h"
#include "time.h"

#include "xmc_gpio.h"
#include "xmc_common.h"

#include <stdio.h>

#define MAX_SPEED   3.0f
#define LOOP_MS     40U
#define PRINT_MS    250U

static uint32_t last_print;

static uint8_t level(XMC_GPIO_PORT_t *port, uint8_t pin)
{
    return (XMC_GPIO_GetInput(port, pin) != 0U) ? 1U : 0U;
}

static void link_init(void)
{
    const XMC_GPIO_CONFIG_t in_pull = {
        .mode = XMC_GPIO_MODE_INPUT_PULL_DOWN
    };

    XMC_GPIO_Init(CLAW_AUTO_PORT, CLAW_AUTO_PIN, &in_pull);
    XMC_GPIO_Init(CLAW_RELEASE_PORT, CLAW_RELEASE_PIN, &in_pull);
    XMC_GPIO_Init(CLAW_CLOSE_PORT, CLAW_CLOSE_PIN, &in_pull);
    XMC_GPIO_Init(CLAW_OPEN_PORT, CLAW_OPEN_PIN, &in_pull);
}

/* Ground says open or close by holding a wire high. The ESP32 already
 * turned the controller buttons and the pick pulses into these levels. */
static void follow_wires(void)
{
    uint8_t close_on = level(CLAW_CLOSE_PORT, CLAW_CLOSE_PIN);
    uint8_t open_on = (uint8_t)(level(CLAW_OPEN_PORT, CLAW_OPEN_PIN) |
                                level(CLAW_RELEASE_PORT, CLAW_RELEASE_PIN));
    float next;
    float delta;

    if (close_on == open_on)
    {
        return;
    }
    next = lx_percent();
    if (close_on != 0U)
    {
        next += MAX_SPEED;
    }
    else
    {
        next -= MAX_SPEED;
    }
    if (next < 0.0f)
    {
        next = 0.0f;
    }
    if (next > 100.0f)
    {
        next = 100.0f;
    }
    delta = next - lx_last_sent();
    if (delta < 0.0f)
    {
        delta = -delta;
    }
    if (delta >= 1.0f)
    {
        lx_set(next, 120U);
    }
    else
    {
        lx_remember(next);
    }
}

static void print_status(void)
{
    char buf[80];

    (void)snprintf(buf, sizeof(buf),
                   "claw=%d%% auto=%u release=%u close=%u open=%u",
                   (int)lx_percent(),
                   (unsigned)level(CLAW_AUTO_PORT, CLAW_AUTO_PIN),
                   (unsigned)level(CLAW_RELEASE_PORT, CLAW_RELEASE_PIN),
                   (unsigned)level(CLAW_CLOSE_PORT, CLAW_CLOSE_PIN),
                   (unsigned)level(CLAW_OPEN_PORT, CLAW_OPEN_PIN));
    uart_write_line(buf);
}

void claw_init(void)
{
    time_init();
    lx_init();
    link_init();
    lx_set(0.0f, 500U);
    uart_write_line("Fetchr claw. Servo P1.14. Commands from the gantry ESP32.");
    uart_write_line("P5.2 close, P5.3 open, P5.1 release. Hold a wire high to move.");
    last_print = 0U;
}

void claw_poll(void)
{
    uint32_t start = time_ms();
    uint32_t elapsed;

    follow_wires();
    if ((time_ms() - last_print) >= PRINT_MS)
    {
        last_print = time_ms();
        print_status();
    }
    elapsed = time_ms() - start;
    if (elapsed < LOOP_MS)
    {
        XMC_Delay(LOOP_MS - elapsed);
    }
}
