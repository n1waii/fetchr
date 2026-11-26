#include "joystick.h"
#include "board.h"
#include "motor.h"

#include "xmc_vadc.h"

static uint8_t joy_enabled;
static int32_t joy_center;

static void vadc_init(void)
{
    const XMC_VADC_GLOBAL_CONFIG_t global_cfg = {
        .clock_config = {
            .analog_clock_divider = 3U,
            .arbiter_clock_divider = 1U
        },
        .class0 = {
            .conversion_mode_standard = XMC_VADC_CONVMODE_12BIT,
            .sample_time_std_conv = 10U
        }
    };
    const XMC_VADC_GROUP_CONFIG_t group_cfg = {
        .class0 = {
            .conversion_mode_standard = XMC_VADC_CONVMODE_12BIT,
            .sample_time_std_conv = 10U
        },
        .arbiter_mode = XMC_VADC_GROUP_ARBMODE_ALWAYS
    };
    const XMC_VADC_BACKGROUND_CONFIG_t bg_cfg = { 0 };
    const XMC_VADC_CHANNEL_CONFIG_t ch_cfg = {
        .result_reg_number = JOY_VADC_RESULT_REG,
        .channel_priority = false,
        .alias_channel = (int8_t)XMC_VADC_CHANNEL_ALIAS_DISABLED
    };

    XMC_VADC_GLOBAL_Init(VADC, &global_cfg);
    XMC_VADC_GROUP_Init(JOY_VADC_GROUP, &group_cfg);
    XMC_VADC_GROUP_SetPowerMode(JOY_VADC_GROUP, XMC_VADC_GROUP_POWERMODE_NORMAL);
    XMC_VADC_GLOBAL_StartupCalibration(VADC);
    XMC_VADC_GLOBAL_BackgroundInit(VADC, &bg_cfg);
    XMC_VADC_GROUP_ChannelInit(JOY_VADC_GROUP, JOY_VADC_CHANNEL, &ch_cfg);
    XMC_VADC_GLOBAL_BackgroundAddChannelToSequence(VADC, JOY_VADC_GROUP_NUM, JOY_VADC_CHANNEL);
    XMC_VADC_GLOBAL_BackgroundEnableContinuousMode(VADC);
    XMC_VADC_GLOBAL_BackgroundTriggerConversion(VADC);
}

static uint16_t joy_read_raw(void)
{
    return (uint16_t)(XMC_VADC_GROUP_GetResult(JOY_VADC_GROUP, JOY_VADC_RESULT_REG) & 0x0FFFU);
}

static void joy_calibrate_center(void)
{
    uint32_t sum = 0U;
    uint32_t i;
    XMC_Delay(20);
    for (i = 0U; i < 16U; ++i)
    {
        sum += joy_read_raw();
        XMC_Delay(2);
    }
    joy_center = (int32_t)(sum / 16U);
}

static int32_t joy_deflection(void)
{
    int32_t stick = (int32_t)joy_read_raw() - joy_center;
#if JOY_INVERT_DIR
    stick = -stick;
#endif
    return stick;
}

static uint32_t period_us_from_deflection(uint32_t mag)
{
    uint32_t max_span;
    uint32_t span;
    uint32_t full_sps;
    uint32_t micro_sps;
    uint32_t period_us;
    const uint32_t min_period_us = (2U * JOY_STEP_HIGH_US);
    uint32_t micro = motor_get_microstep(MOTOR_X);

    if (micro == 0U)
    {
        micro = 16U;
    }

    if (joy_center < ((int32_t)JOY_ADC_MAX - joy_center))
    {
        max_span = (uint32_t)joy_center;
    }
    else
    {
        max_span = JOY_ADC_MAX - (uint32_t)joy_center;
    }
    if (max_span <= (uint32_t)JOY_DEADZONE)
    {
        max_span = (uint32_t)JOY_DEADZONE + 1U;
    }

    span = mag - (uint32_t)JOY_DEADZONE;
    if (span > (max_span - (uint32_t)JOY_DEADZONE))
    {
        span = max_span - (uint32_t)JOY_DEADZONE;
    }

    full_sps = JOY_MIN_FULL_STEPS_PER_SEC +
               ((span * (JOY_MAX_FULL_STEPS_PER_SEC - JOY_MIN_FULL_STEPS_PER_SEC)) /
                (max_span - (uint32_t)JOY_DEADZONE));
    if (full_sps < JOY_MIN_FULL_STEPS_PER_SEC)
    {
        full_sps = JOY_MIN_FULL_STEPS_PER_SEC;
    }
    if (full_sps > JOY_MAX_FULL_STEPS_PER_SEC)
    {
        full_sps = JOY_MAX_FULL_STEPS_PER_SEC;
    }

    micro_sps = full_sps * micro;
    period_us = 1000000U / micro_sps;
    if (period_us < min_period_us)
    {
        period_us = min_period_us;
    }
    return period_us;
}

void joystick_init(void)
{
    joy_enabled = 0U;
    vadc_init();
    joy_calibrate_center();
}

void joystick_set_enabled(uint8_t enable)
{
    joy_enabled = (enable != 0U) ? 1U : 0U;
    if (joy_enabled == 0U)
    {
        motor_set_enabled(MOTOR_X, 0U);
    }
}

uint8_t joystick_is_enabled(void)
{
    return joy_enabled;
}

void joystick_poll(void)
{
    int32_t stick;
    uint32_t mag;

    if (joy_enabled == 0U)
    {
        return;
    }

    stick = joy_deflection();
    mag = (stick < 0) ? (uint32_t)(-stick) : (uint32_t)stick;

    if (mag <= (uint32_t)JOY_DEADZONE)
    {
        if (motor_is_enabled(MOTOR_X) != 0U)
        {
            motor_set_enabled(MOTOR_X, 0U);
        }
        return;
    }

    motor_set_dir(MOTOR_X, (stick > 0) ? 1U : 0U);
    motor_step_once(MOTOR_X, period_us_from_deflection(mag));
}
