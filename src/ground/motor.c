#include "motor.h"
#include "board.h"
#include "calib.h"
#include "cam_link.h"

#include "xmc_gpio.h"

/* A step can last many milliseconds. Drain the cam UART during the wait
 * so a 38400 line is not dropped before the next abort check. */
static uint8_t delay_or_abort(uint32_t us, motor_abort_fn abort_fn)
{
    while (us > 1000U)
    {
        board_delay_us(1000U);
        if ((abort_fn != 0) && (abort_fn() != 0U))
        {
            return 1U;
        }
        us -= 1000U;
    }
    if (us > 0U)
    {
        board_delay_us(us);
    }
    return 0U;
}

typedef struct {
    XMC_GPIO_PORT_t *step_port;
    uint8_t step_pin;
    XMC_GPIO_PORT_t *dir_port;
    uint8_t dir_pin;
} motor_pins_t;

typedef struct {
    uint32_t microstep;
    uint32_t pulse_high_us;
    uint32_t pulse_low_us;
    uint32_t emitted_rising;
    uint8_t dir_level;
    uint8_t reel_dir;
    uint8_t aborted;
} motor_t;

static const motor_pins_t pins[MOTOR_COUNT] = {
    { X_STEP_PORT, X_STEP_PIN, X_DIR_PORT, X_DIR_PIN },
    { Y_STEP_PORT, Y_STEP_PIN, Y_DIR_PORT, Y_DIR_PIN },
    { Z_STEP_PORT, Z_STEP_PIN, Z_DIR_PORT, Z_DIR_PIN },
    { A_STEP_PORT, A_STEP_PIN, A_DIR_PORT, A_DIR_PIN }
};

static const char *const names[MOTOR_COUNT] = { "x", "y", "z", "a" };

static motor_t motors[MOTOR_COUNT];
static uint8_t drivers_enabled;

static motor_t *motor_get(motor_id_t id)
{
    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT)
    {
        return 0;
    }
    return &motors[id];
}

const char *motor_name(motor_id_t id)
{
    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT)
    {
        return "?";
    }
    return names[id];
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
    /* Dir level that winds the spool tighter. Live check: in winds in at 1, 1, 0, 0. */
    static const uint8_t reel_in_level[MOTOR_COUNT] = { 1U, 1U, 0U, 0U };
    uint32_t i;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        XMC_GPIO_Init(pins[i].step_port, pins[i].step_pin, &out_low);
        XMC_GPIO_Init(pins[i].dir_port, pins[i].dir_pin, &out_low);
        /* Matches A4988 with MS1, MS2, and MS3 all shorted (1/16). */
        motors[i].microstep = 16U;
        motors[i].pulse_high_us = 1000U;
        motors[i].pulse_low_us = 1000U;
        motors[i].emitted_rising = 0U;
        motors[i].dir_level = 0U;
        motors[i].reel_dir = reel_in_level[i];
        motors[i].aborted = 0U;
    }

    XMC_GPIO_Init(EN_PORT, EN_PIN, &out_high);
    XMC_GPIO_Init(LED_PORT, LED_PIN, &out_high);
    drivers_enabled = 0U;
}

void motor_set_enabled(motor_id_t id, uint8_t enable)
{
    if (motor_get(id) == 0)
    {
        return;
    }

    if (enable != 0U)
    {
        XMC_GPIO_SetOutputLow(EN_PORT, EN_PIN);
        XMC_Delay(ENABLE_SETTLE_MS);
        XMC_GPIO_SetOutputLow(LED_PORT, LED_PIN);
        drivers_enabled = 1U;
    }
    else
    {
        XMC_GPIO_SetOutputHigh(EN_PORT, EN_PIN);
        XMC_GPIO_SetOutputHigh(LED_PORT, LED_PIN);
        drivers_enabled = 0U;
    }
}

uint8_t motor_is_enabled(motor_id_t id)
{
    if (motor_get(id) == 0)
    {
        return 0U;
    }
    return drivers_enabled;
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
        XMC_GPIO_SetOutputHigh(pins[id].dir_port, pins[id].dir_pin);
    }
    else
    {
        XMC_GPIO_SetOutputLow(pins[id].dir_port, pins[id].dir_pin);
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

void motor_set_reel_dir(motor_id_t id, uint8_t level)
{
    motor_t *m = motor_get(id);
    if (m != 0)
    {
        m->reel_dir = (level != 0U) ? 1U : 0U;
    }
}

uint8_t motor_get_reel_dir(motor_id_t id)
{
    motor_t *m = motor_get(id);
    return (m != 0) ? m->reel_dir : 0U;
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
    if (drivers_enabled == 0U)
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

        XMC_GPIO_SetOutputHigh(pins[id].step_port, pins[id].step_pin);
        if (delay_or_abort(m->pulse_high_us, abort_fn) != 0U)
        {
            XMC_GPIO_SetOutputLow(pins[id].step_port, pins[id].step_pin);
            m->aborted = 1U;
            break;
        }
        XMC_GPIO_SetOutputLow(pins[id].step_port, pins[id].step_pin);
        if (delay_or_abort(m->pulse_low_us, abort_fn) != 0U)
        {
            m->aborted = 1U;
            break;
        }

        m->emitted_rising += 1U;
        done += 1U;
    }

    calib_note_pulses(id, done);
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
    float scale = calib_get_mm_per_pulse(id);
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

uint8_t motor_move_together(const int32_t counts[MOTOR_COUNT],
                            int32_t done[MOTOR_COUNT],
                            uint8_t *aborted,
                            motor_abort_fn abort_fn)
{
    uint32_t abs_count[MOTOR_COUNT];
    uint32_t acc[MOTOR_COUNT];
    uint32_t max_count = 0U;
    uint32_t high_us = 0U;
    uint32_t low_us = 0U;
    uint32_t tick;
    uint32_t i;
    uint8_t stop = 0U;

    if (aborted != 0)
    {
        *aborted = 0U;
    }

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        int32_t c = counts[i];
        if (done != 0)
        {
            done[i] = 0;
        }
        if ((c > (int32_t)PULSE_MAX) || (c < -(int32_t)PULSE_MAX))
        {
            return 0U;
        }
        abs_count[i] = (c < 0) ? (uint32_t)(-c) : (uint32_t)c;
        acc[i] = 0U;
        if (abs_count[i] > max_count)
        {
            max_count = abs_count[i];
        }
    }

    if (max_count == 0U)
    {
        return 1U;
    }

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        if (abs_count[i] == 0U)
        {
            continue;
        }
        if (motors[i].pulse_high_us > high_us)
        {
            high_us = motors[i].pulse_high_us;
        }
        if (motors[i].pulse_low_us > low_us)
        {
            low_us = motors[i].pulse_low_us;
        }
    }
    if (high_us < PULSE_US_MIN)
    {
        high_us = PULSE_US_MIN;
    }
    if (low_us < PULSE_US_MIN)
    {
        low_us = PULSE_US_MIN;
    }

    if (drivers_enabled == 0U)
    {
        motor_set_enabled(MOTOR_X, 1U);
    }

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        uint8_t dir;
        motors[i].aborted = 0U;
        if (abs_count[i] == 0U)
        {
            continue;
        }
        dir = (counts[i] > 0) ? motors[i].reel_dir
                              : (uint8_t)(1U - motors[i].reel_dir);
        motor_set_dir((motor_id_t)i, dir);
    }

    for (tick = 0U; tick < max_count; ++tick)
    {
        uint8_t step[MOTOR_COUNT];

        if ((abort_fn != 0) && (abort_fn() != 0U))
        {
            stop = 1U;
            break;
        }

        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            step[i] = 0U;
            if (abs_count[i] == 0U)
            {
                continue;
            }
            acc[i] += abs_count[i];
            if (acc[i] >= max_count)
            {
                acc[i] -= max_count;
                step[i] = 1U;
            }
        }

        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            if (step[i] != 0U)
            {
                XMC_GPIO_SetOutputHigh(pins[i].step_port, pins[i].step_pin);
            }
        }
        if (delay_or_abort(high_us, abort_fn) != 0U)
        {
            for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
            {
                XMC_GPIO_SetOutputLow(pins[i].step_port, pins[i].step_pin);
            }
            stop = 1U;
            break;
        }
        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            if (step[i] == 0U)
            {
                continue;
            }
            XMC_GPIO_SetOutputLow(pins[i].step_port, pins[i].step_pin);
            motors[i].emitted_rising += 1U;
            if (done != 0)
            {
                done[i] += (counts[i] > 0) ? 1 : -1;
            }
        }
        if (delay_or_abort(low_us, abort_fn) != 0U)
        {
            stop = 1U;
            break;
        }
    }

    if (stop != 0U)
    {
        if (aborted != 0)
        {
            *aborted = 1U;
        }
        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            if (abs_count[i] != 0U)
            {
                motors[i].aborted = 1U;
            }
        }
    }

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        int32_t n = (done != 0) ? done[i] : 0;
        if (n < 0)
        {
            n = -n;
        }
        if (n > 0)
        {
            calib_note_pulses((motor_id_t)i, (uint32_t)n);
        }
    }

    return 1U;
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

    if (drivers_enabled == 0U)
    {
        motor_set_enabled(id, 1U);
    }

    XMC_GPIO_SetOutputHigh(pins[id].step_port, pins[id].step_pin);
    board_delay_us(high_us);
    XMC_GPIO_SetOutputLow(pins[id].step_port, pins[id].step_pin);
    low_us = period_us - high_us;
    if (low_us > 0U)
    {
        board_delay_us(low_us);
    }
    m->emitted_rising += 1U;
}
