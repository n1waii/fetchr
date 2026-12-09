#include "lx.h"
#include "board.h"
#include "time.h"

#include "xmc_gpio.h"

#define LX_BAUD        115200U
#define LX_OPEN_POS    20U
#define LX_CLOSED_POS  720U

static float percent;
static float last_sent = -1.0f;

static void line_high(void)
{
    XMC_GPIO_SetOutputHigh(SERVO_PORT, SERVO_PIN);
}

static void line_low(void)
{
    XMC_GPIO_SetOutputLow(SERVO_PORT, SERVO_PIN);
}

static void send_byte(uint8_t byte)
{
    uint32_t bit = SystemCoreClock / LX_BAUD;
    uint32_t t;
    int i;

    __disable_irq();
    t = DWT->CYCCNT;
    line_low();
    t += bit;
    while ((int32_t)(DWT->CYCCNT - t) < 0)
    {
    }
    for (i = 0; i < 8; ++i)
    {
        if ((byte & 1U) != 0U)
        {
            line_high();
        }
        else
        {
            line_low();
        }
        byte = (uint8_t)(byte >> 1);
        t += bit;
        while ((int32_t)(DWT->CYCCNT - t) < 0)
        {
        }
    }
    line_high();
    t += bit;
    while ((int32_t)(DWT->CYCCNT - t) < 0)
    {
    }
    __enable_irq();
}

static void move_raw(uint16_t pos, uint16_t time_ms)
{
    uint8_t frame[10];
    uint8_t sum = 0U;
    int i;

    if (pos > 1000U)
    {
        pos = 1000U;
    }
    frame[0] = 0x55U;
    frame[1] = 0x55U;
    frame[2] = 0xFEU;
    frame[3] = 7U;
    frame[4] = 1U;
    frame[5] = (uint8_t)(pos & 0xFFU);
    frame[6] = (uint8_t)(pos >> 8);
    frame[7] = (uint8_t)(time_ms & 0xFFU);
    frame[8] = (uint8_t)(time_ms >> 8);
    for (i = 2; i < 9; ++i)
    {
        sum = (uint8_t)(sum + frame[i]);
    }
    frame[9] = (uint8_t)~sum;
    for (i = 0; i < 10; ++i)
    {
        send_byte(frame[i]);
    }
}

void lx_init(void)
{
    const XMC_GPIO_CONFIG_t out = {
        .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SOFT_EDGE
    };

    time_init();
    XMC_GPIO_Init(SERVO_PORT, SERVO_PIN, &out);
    line_high();
}

void lx_remember(float value)
{
    if (value < 0.0f)
    {
        value = 0.0f;
    }
    if (value > 100.0f)
    {
        value = 100.0f;
    }
    percent = value;
}

void lx_set(float value, uint16_t time_ms)
{
    uint16_t pos;

    if (value < 0.0f)
    {
        value = 0.0f;
    }
    if (value > 100.0f)
    {
        value = 100.0f;
    }
    percent = value;
    pos = (uint16_t)(LX_OPEN_POS +
                     (uint16_t)((float)(LX_CLOSED_POS - LX_OPEN_POS) * value / 100.0f));
    move_raw(pos, time_ms);
    last_sent = value;
}

float lx_percent(void)
{
    return percent;
}

float lx_last_sent(void)
{
    return last_sent;
}
