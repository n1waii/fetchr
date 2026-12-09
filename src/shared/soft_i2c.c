#include "soft_i2c.h"
#include "delay.h"
#include "time.h"

#define HALF_US 10U

static void line_low(const soft_i2c_t *bus, uint8_t pin)
{
    XMC_GPIO_SetOutputLow(bus->port, pin);
    XMC_GPIO_SetMode(bus->port, pin, XMC_GPIO_MODE_OUTPUT_PUSH_PULL);
}

static void line_release(const soft_i2c_t *bus, uint8_t pin)
{
    XMC_GPIO_SetMode(bus->port, pin, XMC_GPIO_MODE_INPUT_PULL_UP);
}

static void scl_high(const soft_i2c_t *bus)
{
    uint32_t t0;

    line_release(bus, bus->scl);
    t0 = time_us();
    while ((XMC_GPIO_GetInput(bus->port, bus->scl) == 0U) &&
           ((time_us() - t0) < 2000U))
    {
    }
}

static void scl_low(const soft_i2c_t *bus)
{
    line_low(bus, bus->scl);
}

static void sda_high(const soft_i2c_t *bus)
{
    line_release(bus, bus->sda);
}

static void sda_low(const soft_i2c_t *bus)
{
    line_low(bus, bus->sda);
}

static void i2c_start(const soft_i2c_t *bus)
{
    sda_high(bus);
    scl_high(bus);
    board_delay_us(HALF_US);
    sda_low(bus);
    board_delay_us(HALF_US);
    scl_low(bus);
    board_delay_us(HALF_US);
}

static void i2c_stop(const soft_i2c_t *bus)
{
    sda_low(bus);
    board_delay_us(HALF_US);
    scl_high(bus);
    board_delay_us(HALF_US);
    sda_high(bus);
    board_delay_us(HALF_US);
}

static uint8_t i2c_write(const soft_i2c_t *bus, uint8_t byte)
{
    int bit;
    uint8_t ack;

    for (bit = 7; bit >= 0; --bit)
    {
        if ((byte & (uint8_t)(1U << bit)) != 0U)
        {
            sda_high(bus);
        }
        else
        {
            sda_low(bus);
        }
        board_delay_us(HALF_US);
        scl_high(bus);
        board_delay_us(HALF_US);
        scl_low(bus);
    }
    sda_high(bus);
    board_delay_us(HALF_US);
    scl_high(bus);
    board_delay_us(HALF_US);
    ack = (XMC_GPIO_GetInput(bus->port, bus->sda) == 0U) ? 1U : 0U;
    scl_low(bus);
    board_delay_us(HALF_US);
    return ack;
}

static uint8_t i2c_read(const soft_i2c_t *bus, uint8_t ack)
{
    uint8_t byte = 0U;
    int bit;

    sda_high(bus);
    for (bit = 7; bit >= 0; --bit)
    {
        board_delay_us(HALF_US);
        scl_high(bus);
        board_delay_us(HALF_US);
        if (XMC_GPIO_GetInput(bus->port, bus->sda) != 0U)
        {
            byte = (uint8_t)(byte | (uint8_t)(1U << bit));
        }
        scl_low(bus);
    }
    if (ack != 0U)
    {
        sda_low(bus);
    }
    else
    {
        sda_high(bus);
    }
    board_delay_us(HALF_US);
    scl_high(bus);
    board_delay_us(HALF_US);
    scl_low(bus);
    sda_high(bus);
    board_delay_us(HALF_US);
    return byte;
}

void soft_i2c_init(const soft_i2c_t *bus)
{
    time_init();
    sda_high(bus);
    scl_high(bus);
}

uint8_t soft_i2c_probe(const soft_i2c_t *bus, uint8_t addr7)
{
    uint8_t ok;

    i2c_start(bus);
    ok = i2c_write(bus, (uint8_t)(addr7 << 1));
    i2c_stop(bus);
    return ok;
}

uint8_t soft_i2c_read_block(const soft_i2c_t *bus, uint8_t addr7,
                            uint8_t reg, uint8_t *out, uint8_t n)
{
    uint8_t i;

    i2c_start(bus);
    if (i2c_write(bus, (uint8_t)(addr7 << 1)) == 0U)
    {
        i2c_stop(bus);
        return 0U;
    }
    if (i2c_write(bus, reg) == 0U)
    {
        i2c_stop(bus);
        return 0U;
    }
    i2c_start(bus);
    if (i2c_write(bus, (uint8_t)((addr7 << 1) | 1U)) == 0U)
    {
        i2c_stop(bus);
        return 0U;
    }
    for (i = 0U; i < n; ++i)
    {
        out[i] = i2c_read(bus, (i + 1U < n) ? 1U : 0U);
    }
    i2c_stop(bus);
    return 1U;
}
