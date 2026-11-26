#include "motor.h"
#include "board.h"
#include "calib.h"

#include "xmc_gpio.h"

typedef struct {
    uint32_t microstep;
    uint32_t pulse_high_us;
    uint32_t pulse_low_us;
    uint32_t emitted_rising;
    uint8_t dir_level;
    uint8_t enabled;
    uint8_t aborted;
} motor_t;

static motor_t motors[1];

static motor_t *motor_get(motor_id_t id)
{
    if (id != MOTOR_X)
    {
        return 0;
    }
    return &motors[0];
}

void motor_init(void)
{
    const XMC_GPIO_CONFIG_t out_low = {
        .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_LOW,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SHARP_EDGE
    };
    const XMC_GPIO_CONFIG_t out_high = {
        .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SHARP_EDGE
    };

    XMC_GPIO_Init(STEP_PORT, STEP_PIN, &out_low);
    XMC_GPIO_Init(DIR_PORT, DIR_PIN, &out_low);
    XMC_GPIO_Init(EN_PORT, EN_PIN, &out_high);
    XMC_GPIO_Init(LED_PORT, LED_PIN, &out_high);

    motors[0].microstep = 16U;
    motors[0].pulse_high_us = 5000U;
    motors[0].pulse_low_us = 5000U;
    motors[0].emitted_rising = 0U;
    motors[0].dir_level = 0U;
    motors[0].enabled = 0U;
    motors[0].aborted = 0U;
}

void motor_set_enabled(motor_id_t id, uint8_t enable)
{
    motor_t *m = motor_get(id);
    if (m == 0)
    {
        return;
    }

    if (enable != 0U)
    {
        XMC_GPIO_SetOutputLow(EN_PORT, EN_PIN);
        XMC_Delay(ENABLE_SETTLE_MS);
        XMC_GPIO_SetOutputLow(LED_PORT, LED_PIN);
    }
    else
    {
        XMC_GPIO_SetOutputHigh(EN_PORT, EN_PIN);
        XMC_GPIO_SetOutputHigh(LED_PORT, LED_PIN);
    }
    m->enabled = (enable != 0U) ? 1U : 0U;
}

uint8_t motor_is_enabled(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->enabled : 0U;
}

void motor_set_dir(motor_id_t id, uint8_t level)
{
    motor_t *m = motor_get(id);
    if (m == 0)
    {
        return;
    }

    m->dir_level = (level != 0U) ? 1U : 0U;
    if (m->dir_level != 0U)
    {
        XMC_GPIO_SetOutputHigh(DIR_PORT, DIR_PIN);
    }
    else
    {
        XMC_GPIO_SetOutputLow(DIR_PORT, DIR_PIN);
    }
    board_delay_us(DIR_SETUP_US);
}

void motor_toggle_dir(motor_id_t id)
{
    motor_t *m = motor_get(id);
    if (m == 0)
    {
        return;
    }
    motor_set_dir(id, (uint8_t)(1U - m->dir_level));
}

uint8_t motor_get_dir(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->dir_level : 0U;
}

uint8_t motor_set_microstep(motor_id_t id, uint32_t micro)
{
    motor_t *m = motor_get(id);
    if (m == 0)
    {
        return 0U;
    }
    if ((micro != 1U) && (micro != 2U) && (micro != 4U) && (micro != 8U) && (micro != 16U))
    {
        return 0U;
    }
    m->microstep = micro;
    return 1U;
}

uint32_t motor_get_microstep(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->microstep : 0U;
}

uint8_t motor_set_pulse_us(motor_id_t id, uint32_t us)
{
    motor_t *m = motor_get(id);
    if ((m == 0) || (us < PULSE_US_MIN))
    {
        return 0U;
    }
    m->pulse_high_us = us;
    m->pulse_low_us = us;
    return 1U;
}

uint32_t motor_get_pulse_high_us(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->pulse_high_us : 0U;
}

uint32_t motor_get_pulse_low_us(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->pulse_low_us : 0U;
}

uint32_t motor_emitted(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->emitted_rising : 0U;
}

uint8_t motor_was_aborted(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->aborted : 0U;
}

uint32_t motor_move_pulses(motor_id_t id, uint32_t count, motor_abort_fn abort_fn)
{
    motor_t *m = motor_get(id);
    uint32_t i;
    uint32_t done = 0U;

    if ((m == 0) || (count == 0U) || (count > PULSE_MAX))
    {
        return 0U;
    }

    m->aborted = 0U;
    if (m->enabled == 0U)
    {
        motor_set_enabled(id, 1U);
    }
    motor_set_dir(id, m->dir_level);

    for (i = 0U; i < count; ++i)
    {
        if ((abort_fn != 0) && (abort_fn() != 0U))
        {
            m->aborted = 1U;
            break;
        }

        XMC_GPIO_SetOutputHigh(STEP_PORT, STEP_PIN);
        board_delay_us(m->pulse_high_us);
        XMC_GPIO_SetOutputLow(STEP_PORT, STEP_PIN);
        board_delay_us(m->pulse_low_us);

        m->emitted_rising += 1U;
        done += 1U;
    }

    calib_note_pulses(done);
    return done;
}

uint32_t motor_turn_revs(motor_id_t id, uint32_t revs, motor_abort_fn abort_fn)
{
    motor_t *m = motor_get(id);
    unsigned long pulses;

    if ((m == 0) || (revs == 0U))
    {
        return 0U;
    }

    pulses = (unsigned long)revs * 200UL * (unsigned long)m->microstep;
    if (pulses > PULSE_MAX)
    {
        return 0U;
    }
    return motor_move_pulses(id, (uint32_t)pulses, abort_fn);
}

uint32_t motor_move_mm(motor_id_t id, float mm, motor_abort_fn abort_fn)
{
    float scale = calib_get_mm_per_pulse();
    long pulses;

    if ((scale <= 0.0f) || (mm <= 0.0f))
    {
        return 0U;
    }

    pulses = (long)((mm / scale) + 0.5f);
    if ((pulses <= 0) || (pulses > (long)PULSE_MAX))
    {
        return 0U;
    }
    return motor_move_pulses(id, (uint32_t)pulses, abort_fn);
}

void motor_step_once(motor_id_t id, uint32_t period_us)
{
    motor_t *m = motor_get(id);
    uint32_t high_us = JOY_STEP_HIGH_US;
    uint32_t low_us;

    if (m == 0)
    {
        return;
    }
    if (period_us < (2U * high_us))
    {
        period_us = 2U * high_us;
    }

    if (m->enabled == 0U)
    {
        motor_set_enabled(id, 1U);
    }

    XMC_GPIO_SetOutputHigh(STEP_PORT, STEP_PIN);
    board_delay_us(high_us);
    XMC_GPIO_SetOutputLow(STEP_PORT, STEP_PIN);
    low_us = period_us - high_us;
    if (low_us > 0U)
    {
        board_delay_us(low_us);
    }
    m->emitted_rising += 1U;
}
