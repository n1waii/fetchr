#include "calib.h"
#include "uart.h"

#include <stdio.h>

typedef struct {
    uint32_t load_g;
    float mm_per_pulse;
    uint32_t last_pulses;
} calib_t;

static calib_t calib;

void calib_init(void)
{
    calib.load_g = 0U;
    calib.mm_per_pulse = 0.0f;
    calib.last_pulses = 0U;
}

void calib_set_load(uint32_t grams)
{
    calib.load_g = grams;
}

uint32_t calib_get_load(void)
{
    return calib.load_g;
}

uint8_t calib_set_scale(float mm_per_pulse)
{
    if (mm_per_pulse <= 0.0f)
    {
        return 0U;
    }
    calib.mm_per_pulse = mm_per_pulse;
    return 1U;
}

float calib_get_mm_per_pulse(void)
{
    return calib.mm_per_pulse;
}

void calib_note_pulses(uint32_t pulses)
{
    calib.last_pulses = pulses;
}

uint32_t calib_last_pulses(void)
{
    return calib.last_pulses;
}

uint8_t calib_from_travel(float start_mm, float end_mm)
{
    float travel;
    float scale;

    if (calib.last_pulses == 0U)
    {
        return 0U;
    }

    travel = end_mm - start_mm;
    if (travel < 0.0f)
    {
        travel = -travel;
    }
    if (travel <= 0.0f)
    {
        return 0U;
    }

    scale = travel / (float)calib.last_pulses;
    return calib_set_scale(scale);
}

void calib_print(void)
{
    char buf[128];
    (void)snprintf(buf, sizeof(buf),
                   "load_g=%lu mm/pulse=%.6f last_pulses=%lu",
                   (unsigned long)calib.load_g,
                   (double)calib.mm_per_pulse,
                   (unsigned long)calib.last_pulses);
    uart_write_line(buf);
}
