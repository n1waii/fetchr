#include "calib.h"
#include "uart.h"

#include <stdio.h>

typedef struct {
    float mm_per_pulse;
    uint32_t last_pulses;
} calib_axis_t;

/* Weighed hanging stack. Extra wires are about ±2 g, not included. */
#define CALIB_LOAD_G_DEFAULT 393U

/* Ruler readings over 8000 pulses. X: 61 mm to 32.8 mm. */
#define CALIB_X_MM_PER_PULSE 0.003525f
#define CALIB_Y_MM_PER_PULSE 0.003425f
#define CALIB_Z_MM_PER_PULSE 0.003525f
#define CALIB_A_MM_PER_PULSE 0.003512f
#define CALIB_LAST_PULSES    8000U

static uint32_t load_g;
static calib_axis_t axis[MOTOR_COUNT];

static calib_axis_t *axis_get(motor_id_t id)
{
    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT)
    {
        return 0;
    }
    return &axis[id];
}

void calib_init(void)
{
    uint32_t i;

    load_g = CALIB_LOAD_G_DEFAULT;
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        axis[i].mm_per_pulse = 0.0f;
        axis[i].last_pulses = 0U;
    }
    axis[MOTOR_X].mm_per_pulse = CALIB_X_MM_PER_PULSE;
    axis[MOTOR_X].last_pulses = CALIB_LAST_PULSES;
    axis[MOTOR_Y].mm_per_pulse = CALIB_Y_MM_PER_PULSE;
    axis[MOTOR_Y].last_pulses = CALIB_LAST_PULSES;
    axis[MOTOR_Z].mm_per_pulse = CALIB_Z_MM_PER_PULSE;
    axis[MOTOR_Z].last_pulses = CALIB_LAST_PULSES;
    axis[MOTOR_A].mm_per_pulse = CALIB_A_MM_PER_PULSE;
    axis[MOTOR_A].last_pulses = CALIB_LAST_PULSES;
}

void calib_set_load(uint32_t grams)
{
    load_g = grams;
}

uint32_t calib_get_load(void)
{
    return load_g;
}

uint8_t calib_set_scale(motor_id_t id, float mm_per_pulse)
{
    calib_axis_t *a = axis_get(id);
    if ((a == 0) || (mm_per_pulse <= 0.0f))
    {
        return 0U;
    }
    a->mm_per_pulse = mm_per_pulse;
    return 1U;
}

float calib_get_mm_per_pulse(motor_id_t id)
{
    calib_axis_t *a = axis_get(id);
    return (a != 0) ? a->mm_per_pulse : 0.0f;
}

void calib_note_pulses(motor_id_t id, uint32_t pulses)
{
    calib_axis_t *a = axis_get(id);
    if (a != 0)
    {
        a->last_pulses = pulses;
    }
}

uint32_t calib_last_pulses(motor_id_t id)
{
    calib_axis_t *a = axis_get(id);
    return (a != 0) ? a->last_pulses : 0U;
}

uint8_t calib_from_travel(motor_id_t id, float start_mm, float end_mm)
{
    calib_axis_t *a = axis_get(id);
    float travel;
    float scale;

    if ((a == 0) || (a->last_pulses == 0U))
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

    scale = travel / (float)a->last_pulses;
    return calib_set_scale(id, scale);
}

static void format_milli(char *out, size_t n, float value, uint32_t places)
{
    uint32_t mul = 1U;
    uint32_t i;
    int32_t scaled;
    int32_t whole;
    int32_t frac;

    for (i = 0U; i < places; ++i)
    {
        mul *= 10U;
    }
    if (value < 0.0f)
    {
        value = -value;
    }
    scaled = (int32_t)((value * (float)mul) + 0.5f);
    whole = scaled / (int32_t)mul;
    frac = scaled % (int32_t)mul;
    if (places == 6U)
    {
        (void)snprintf(out, n, "%ld.%06ld", (long)whole, (long)frac);
    }
    else
    {
        (void)snprintf(out, n, "%ld.%03ld", (long)whole, (long)frac);
    }
}

void calib_print(void)
{
    char buf[128];
    char num[24];
    uint32_t i;

    (void)snprintf(buf, sizeof(buf), "load_g=%lu", (unsigned long)load_g);
    uart_write_line(buf);

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        format_milli(num, sizeof(num), axis[i].mm_per_pulse, 6U);
        (void)snprintf(buf, sizeof(buf),
                       "%s mm/pulse=%s last_pulses=%lu",
                       motor_name((motor_id_t)i),
                       num,
                       (unsigned long)axis[i].last_pulses);
        uart_write_line(buf);
    }
}
