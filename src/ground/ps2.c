#include "ps2.h"
#include "board.h"
#include "calib.h"
#include "motion.h"
#include "motor.h"

#include "xmc_gpio.h"
#include "xmc_scu.h"

/* PlayStation controller on the pins from tanish_code/fetchr_motors_4.ino.
 * Sticks jog the gantry through motor_set_dir and motor_step_once.
 * Claw buttons drive the four wires the sender ESP32 already reads.
 * P5.5 carries the stick bytes to that ESP32. Motor A stays on P3.7/P3.9. */

#define PS2_CLK_PORT   XMC_GPIO_PORT5
#define PS2_CLK_PIN    2U
#define PS2_ATT_PORT   XMC_GPIO_PORT5
#define PS2_ATT_PIN    3U
#define PS2_CMD_PORT   XMC_GPIO_PORT5
#define PS2_CMD_PIN    4U
#define PS2_DAT_PORT   XMC_GPIO_PORT1
#define PS2_DAT_PIN    15U

#define LINK_AUTO_PORT    XMC_GPIO_PORT5
#define LINK_AUTO_PIN     6U
#define LINK_RELEASE_PORT XMC_GPIO_PORT5
#define LINK_RELEASE_PIN  7U
#define LINK_CLOSE_PORT   XMC_GPIO_PORT1
#define LINK_CLOSE_PIN    14U
#define LINK_OPEN_PORT    XMC_GPIO_PORT2
#define LINK_OPEN_PIN     13U

#define STICK_TX_PORT  XMC_GPIO_PORT5
#define STICK_TX_PIN   5U
#define STICK_BAUD     115200U

#define BTN_L3   1U
#define BTN_R3   2U
#define BTN_R2   9U
#define BTN_R1   11U

#define STICK_CENTER 128
#define DEADZONE     30
/* Pick steps are 1000 us high and 1000 us low, 500 steps per second.
 * Full stick matches that. A light stick is slower. */
#define MAX_PPS      500U
#define MIN_PPS      30U
#define POLL_MS      30U
#define LOST_LIMIT   10U
#define STEP_GAP_US  10U

/* Same corner mix as the Tanish sketch: left stick is side and front,
 * right stick vertical is up. */
static const int8_t k_side[MOTOR_COUNT] = { -1, -1, 1, 1 };
static const int8_t k_front[MOTOR_COUNT] = { 1, -1, -1, 1 };

static uint32_t cpu_hz;
static uint32_t cycles_per_bit;
static uint32_t poll_cycles;
static uint32_t last_poll_cyc;
static uint32_t step_period_cyc[MOTOR_COUNT];
static uint32_t last_step_cyc[MOTOR_COUNT];
static uint8_t last_dir[MOTOR_COUNT];

static uint8_t ps2_bad;
static uint8_t ps2_ok;
static uint8_t auto_mode;
static uint16_t prev_buttons;
static float cmd_up;
static float cmd_side;
static float cmd_front;
static uint8_t raw_lx;
static uint8_t raw_ly;
static uint8_t raw_ry;

static const XMC_GPIO_CONFIG_t out_high = {
    .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
    .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
    .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SHARP_EDGE
};

static const XMC_GPIO_CONFIG_t out_low = {
    .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
    .output_level = XMC_GPIO_OUTPUT_LEVEL_LOW,
    .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SHARP_EDGE
};

static const XMC_GPIO_CONFIG_t in_pullup = {
    .mode = XMC_GPIO_MODE_INPUT_PULL_UP
};

static void pin_high(XMC_GPIO_PORT_t *port, uint8_t pin)
{
    XMC_GPIO_SetOutputHigh(port, pin);
}

static void pin_low(XMC_GPIO_PORT_t *port, uint8_t pin)
{
    XMC_GPIO_SetOutputLow(port, pin);
}

static void link_set(XMC_GPIO_PORT_t *port, uint8_t pin, uint8_t on)
{
    if (on != 0U)
    {
        pin_high(port, pin);
    }
    else
    {
        pin_low(port, pin);
    }
}

static void link_all_low(void)
{
    link_set(LINK_AUTO_PORT, LINK_AUTO_PIN, 0U);
    link_set(LINK_RELEASE_PORT, LINK_RELEASE_PIN, 0U);
    link_set(LINK_CLOSE_PORT, LINK_CLOSE_PIN, 0U);
    link_set(LINK_OPEN_PORT, LINK_OPEN_PIN, 0U);
}

static void wait_bit(void)
{
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles_per_bit)
    {
    }
}

static void tx_byte(uint8_t value)
{
    uint32_t i;

    pin_low(STICK_TX_PORT, STICK_TX_PIN);
    wait_bit();
    for (i = 0U; i < 8U; ++i)
    {
        if ((value & 1U) != 0U)
        {
            pin_high(STICK_TX_PORT, STICK_TX_PIN);
        }
        else
        {
            pin_low(STICK_TX_PORT, STICK_TX_PIN);
        }
        value = (uint8_t)(value >> 1);
        wait_bit();
    }
    pin_high(STICK_TX_PORT, STICK_TX_PIN);
    wait_bit();
}

static void send_sticks(void)
{
    uint8_t sum = (uint8_t)(raw_lx ^ raw_ly ^ raw_ry);

    __disable_irq();
    tx_byte(0xA5U);
    tx_byte(raw_lx);
    tx_byte(raw_ly);
    tx_byte(raw_ry);
    tx_byte(sum);
    __enable_irq();
}

static uint8_t ps2_byte(uint8_t out)
{
    uint8_t in = 0U;
    uint32_t i;

    for (i = 0U; i < 8U; ++i)
    {
        if ((out & (1U << i)) != 0U)
        {
            pin_high(PS2_CMD_PORT, PS2_CMD_PIN);
        }
        else
        {
            pin_low(PS2_CMD_PORT, PS2_CMD_PIN);
        }
        pin_low(PS2_CLK_PORT, PS2_CLK_PIN);
        board_delay_us(15U);
        if (XMC_GPIO_GetInput(PS2_DAT_PORT, PS2_DAT_PIN) != 0U)
        {
            in = (uint8_t)(in | (1U << i));
        }
        pin_high(PS2_CLK_PORT, PS2_CLK_PIN);
        board_delay_us(15U);
    }
    pin_high(PS2_CMD_PORT, PS2_CMD_PIN);
    board_delay_us(20U);
    return in;
}

static void ps2_transfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    uint32_t i;

    pin_low(PS2_ATT_PORT, PS2_ATT_PIN);
    board_delay_us(20U);
    for (i = 0U; i < n; ++i)
    {
        uint8_t r = ps2_byte(tx[i]);
        if (rx != 0)
        {
            rx[i] = r;
        }
    }
    pin_high(PS2_ATT_PORT, PS2_ATT_PIN);
    board_delay_us(50U);
}

static void ps2_config_analog(void)
{
    static const uint8_t enter_cfg[] = { 0x01U, 0x43U, 0x00U, 0x01U, 0x00U };
    static const uint8_t set_analog[] = {
        0x01U, 0x44U, 0x00U, 0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    static const uint8_t exit_cfg[] = {
        0x01U, 0x43U, 0x00U, 0x00U, 0x5AU, 0x5AU, 0x5AU, 0x5AU, 0x5AU
    };

    ps2_transfer(enter_cfg, 0, (uint32_t)sizeof(enter_cfg));
    XMC_Delay(5);
    ps2_transfer(set_analog, 0, (uint32_t)sizeof(set_analog));
    XMC_Delay(5);
    ps2_transfer(exit_cfg, 0, (uint32_t)sizeof(exit_cfg));
    XMC_Delay(5);
}

static float stick_value(uint8_t raw, uint8_t invert)
{
    int d = (int)raw - STICK_CENTER;
    float v;

    if (invert != 0U)
    {
        d = -d;
    }
    if ((d > -DEADZONE) && (d < DEADZONE))
    {
        return 0.0f;
    }
    if (d > 0)
    {
        v = (float)(d - DEADZONE) / (float)(127 - DEADZONE);
    }
    else
    {
        v = (float)(d + DEADZONE) / (float)(128 - DEADZONE);
    }
    if (v > 1.0f)
    {
        v = 1.0f;
    }
    if (v < -1.0f)
    {
        v = -1.0f;
    }
    return v;
}

static void speeds_from_sticks(void)
{
    uint32_t i;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        float v = cmd_up + (cmd_side * (float)k_side[i]) + (cmd_front * (float)k_front[i]);
        float mag;
        uint32_t pps;

        if (v > 1.0f)
        {
            v = 1.0f;
        }
        if (v < -1.0f)
        {
            v = -1.0f;
        }
        if (v == 0.0f)
        {
            step_period_cyc[i] = 0U;
            continue;
        }

        mag = (v > 0.0f) ? v : -v;
        pps = MIN_PPS + (uint32_t)((float)(MAX_PPS - MIN_PPS) * mag);
        if (pps < 1U)
        {
            pps = 1U;
        }
        step_period_cyc[i] = cpu_hz / pps;
    }
}

static void stop_steps(void)
{
    uint32_t i;

    cmd_up = 0.0f;
    cmd_side = 0.0f;
    cmd_front = 0.0f;
    raw_lx = (uint8_t)STICK_CENTER;
    raw_ly = (uint8_t)STICK_CENTER;
    raw_ry = (uint8_t)STICK_CENTER;
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        step_period_cyc[i] = 0U;
    }
}

static void handle_buttons(uint16_t buttons)
{
    uint16_t pressed = (uint16_t)(buttons & (uint16_t)~prev_buttons);

    prev_buttons = buttons;
    if ((pressed & (1U << BTN_R3)) != 0U)
    {
        auto_mode = (auto_mode == 0U) ? 1U : 0U;
    }
    link_set(LINK_AUTO_PORT, LINK_AUTO_PIN, auto_mode);
    link_set(LINK_RELEASE_PORT, LINK_RELEASE_PIN, (buttons & (1U << BTN_L3)) != 0U);
    link_set(LINK_CLOSE_PORT, LINK_CLOSE_PIN, (buttons & (1U << BTN_R1)) != 0U);
    link_set(LINK_OPEN_PORT, LINK_OPEN_PIN, (buttons & (1U << BTN_R2)) != 0U);
}

static void read_controller(void)
{
    static const uint8_t poll[9] = { 0x01U, 0x42U, 0x00U, 0U, 0U, 0U, 0U, 0U, 0U };
    uint8_t r[9];
    uint8_t ok;

    ps2_transfer(poll, r, 9U);
    ok = (r[2] == 0x5AU) ? 1U : 0U;
    if ((ok != 0U) && (r[1] == 0x41U))
    {
        ps2_config_analog();
        ok = 0U;
    }
    if (ok != 0U)
    {
        uint16_t buttons = (uint16_t)~((uint16_t)r[3] | ((uint16_t)r[4] << 8));

        ps2_bad = 0U;
        ps2_ok = 1U;
        raw_lx = r[7];
        raw_ly = r[8];
        raw_ry = r[6];
        cmd_side = stick_value(raw_lx, 0U);
        cmd_front = stick_value(raw_ly, 1U);
        cmd_up = stick_value(raw_ry, 1U);
        speeds_from_sticks();
        handle_buttons(buttons);
    }
    else
    {
        ps2_bad++;
        if (ps2_bad >= LOST_LIMIT)
        {
            ps2_ok = 0U;
            stop_steps();
            link_all_low();
            ps2_config_analog();
            ps2_bad = 0U;
        }
    }
    send_sticks();
}

static void step_due(uint32_t now)
{
    uint32_t i;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        uint8_t level;
        float v;

        if (step_period_cyc[i] == 0U)
        {
            continue;
        }
        if ((now - last_step_cyc[i]) < step_period_cyc[i])
        {
            continue;
        }
        last_step_cyc[i] = now;

        v = cmd_up + (cmd_side * (float)k_side[i]) + (cmd_front * (float)k_front[i]);
        if (v > 1.0f)
        {
            v = 1.0f;
        }
        if (v < -1.0f)
        {
            v = -1.0f;
        }
        if (v == 0.0f)
        {
            continue;
        }
        level = motor_get_reel_dir((motor_id_t)i);
        if (v < 0.0f)
        {
            level = (uint8_t)(1U - level);
        }
        if (last_dir[i] != level)
        {
            motor_set_dir((motor_id_t)i, level);
            last_dir[i] = level;
        }
        motor_step_once((motor_id_t)i, STEP_GAP_US);
        {
            float scale = calib_get_mm_per_pulse((motor_id_t)i);
            if (scale > 0.0f)
            {
                motion_note_reel((motor_id_t)i, (v > 0.0f) ? scale : -scale);
            }
        }
    }
}

void ps2_init(void)
{
    uint32_t i;

    cpu_hz = XMC_SCU_CLOCK_GetCpuClockFrequency();
    if (cpu_hz < 1000000U)
    {
        cpu_hz = 144000000U;
    }
    cycles_per_bit = (cpu_hz + (STICK_BAUD / 2U)) / STICK_BAUD;
    poll_cycles = (cpu_hz / 1000U) * POLL_MS;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    XMC_GPIO_Init(PS2_CLK_PORT, PS2_CLK_PIN, &out_high);
    XMC_GPIO_Init(PS2_ATT_PORT, PS2_ATT_PIN, &out_high);
    XMC_GPIO_Init(PS2_CMD_PORT, PS2_CMD_PIN, &out_high);
    XMC_GPIO_Init(PS2_DAT_PORT, PS2_DAT_PIN, &in_pullup);
    XMC_GPIO_Init(STICK_TX_PORT, STICK_TX_PIN, &out_high);
    XMC_GPIO_Init(LINK_AUTO_PORT, LINK_AUTO_PIN, &out_low);
    XMC_GPIO_Init(LINK_RELEASE_PORT, LINK_RELEASE_PIN, &out_low);
    XMC_GPIO_Init(LINK_CLOSE_PORT, LINK_CLOSE_PIN, &out_low);
    XMC_GPIO_Init(LINK_OPEN_PORT, LINK_OPEN_PIN, &out_low);

    raw_lx = (uint8_t)STICK_CENTER;
    raw_ly = (uint8_t)STICK_CENTER;
    raw_ry = (uint8_t)STICK_CENTER;
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        last_dir[i] = 0xFFU;
        step_period_cyc[i] = 0U;
    }

    XMC_Delay(300);
    ps2_config_analog();
    last_poll_cyc = DWT->CYCCNT;
}

void ps2_claw_open(uint8_t on)
{
    link_set(LINK_OPEN_PORT, LINK_OPEN_PIN, on);
}

void ps2_claw_close(uint8_t on)
{
    link_set(LINK_CLOSE_PORT, LINK_CLOSE_PIN, on);
}

void ps2_claw_release(uint8_t on)
{
    link_set(LINK_RELEASE_PORT, LINK_RELEASE_PIN, on);
}

void ps2_poll(void)
{
    uint32_t now = DWT->CYCCNT;

    if ((now - last_poll_cyc) >= poll_cycles)
    {
        last_poll_cyc = now;
        read_controller();
    }
    step_due(DWT->CYCCNT);
}
