#include "pick.h"
#include "cam_link.h"
#include "motion.h"
#include "motor.h"
#include "ps2.h"
#include "uart.h"
#include "fmt.h"
#include "time.h"

#include "xmc_common.h"

#include <stdio.h>

#define MAX_STEP_MM      4.0f
#define TRAVEL_CAP_MM    80.0f
#define MAX_STEPS        40U
#define LINK_STALE_MS    500U
/* One bad claw frame is skipped. This many new lines in a row ends the pick. */
#define SIGHT_MISS_LIMIT 10U

static uint8_t claw_sig = 3U;
static uint8_t block_sig = 1U;
static uint8_t bin_sig = 2U;
static float tol_px = 1.0f;
/* Pixel +x/+y walked the load the wrong way on the bench. */
static float gxx = -0.15f;
static float gxy = 0.0f;
static float gyx = 0.0f;
static float gyy = -0.15f;
static float down_mm = 20.0f;
static float lift_mm = 20.0f;
static float drop_dx;
static float drop_dy;
static float clear_mm = 10.0f;
static uint32_t open_ms = 1400U;
static uint32_t close_ms = 1400U;
static uint8_t block_have;
static uint8_t block_px;
static uint8_t block_py;
static uint8_t bin_have;
static uint8_t bin_px;
static uint8_t bin_py;

static motor_abort_fn user_abort;

static void echo_mm(const char *name, float mm)
{
    char num[16];
    char buf[48];

    fmt_tenth(num, sizeof(num), mm);
    (void)snprintf(buf, sizeof(buf), "%s %s mm", name, num);
    uart_write_line(buf);
}

static uint8_t drivers_on(void)
{
    return (uint8_t)((motor_is_enabled(MOTOR_X) != 0U) &&
                     (motor_is_enabled(MOTOR_Y) != 0U) &&
                     (motor_is_enabled(MOTOR_Z) != 0U) &&
                     (motor_is_enabled(MOTOR_A) != 0U));
}

static uint8_t step_abort(void)
{
    cam_link_poll();
    if ((user_abort != 0) && (user_abort() != 0U))
    {
        return 1U;
    }
    return 0U;
}

static void claws_low(void)
{
    ps2_claw_open(0U);
    ps2_claw_close(0U);
    ps2_claw_release(0U);
}

static uint8_t hold(void (*set_pin)(uint8_t), uint32_t ms)
{
    uint32_t left = ms;

    set_pin(1U);
    while (left > 0U)
    {
        uint32_t slice = (left > 20U) ? 20U : left;

        XMC_Delay(slice);
        left -= slice;
        if (step_abort() != 0U)
        {
            set_pin(0U);
            return 1U;
        }
    }
    set_pin(0U);
    return 0U;
}

static float clampf(float v, float limit)
{
    if (v > limit)
    {
        return limit;
    }
    if (v < -limit)
    {
        return -limit;
    }
    return v;
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static void forget_sights(void)
{
    block_have = 0U;
    bin_have = 0U;
}

static void take_sight(uint8_t *have, uint8_t *px, uint8_t *py,
                       const cam_blob_t *blob, const char *name)
{
    char buf[48];

    if ((blob == 0) || (*have != 0U) || (blob->seen == 0U))
    {
        return;
    }
    *have = 1U;
    *px = blob->x;
    *py = blob->y;
    (void)snprintf(buf, sizeof(buf), "%s saved px=(%u,%u)",
                   name, (unsigned)*px, (unsigned)*py);
    uart_write_line(buf);
}

/* Block and bin stay where they were first seen. The claw is not saved. */
static void take_fixed_sights(void)
{
    take_sight(&block_have, &block_px, &block_py,
               cam_link_blob(block_sig), "block");
    take_sight(&bin_have, &bin_px, &bin_py,
               cam_link_blob(bin_sig), "bin");
}

static uint8_t fixed_px(uint8_t sig, uint8_t *x, uint8_t *y)
{
    if ((sig == block_sig) && (block_have != 0U))
    {
        *x = block_px;
        *y = block_py;
        return 1U;
    }
    if ((sig == bin_sig) && (bin_have != 0U))
    {
        *x = bin_px;
        *y = bin_py;
        return 1U;
    }
    return 0U;
}

static uint8_t sigs_differ(void)
{
    return (uint8_t)((claw_sig != block_sig) &&
                     (claw_sig != bin_sig) &&
                     (block_sig != bin_sig));
}

static uint8_t assign_sig(uint8_t *slot, uint8_t sig, const char *name)
{
    char buf[40];
    uint8_t prev = *slot;

    *slot = sig;
    if (sigs_differ() == 0U)
    {
        *slot = prev;
        uart_write_line("claw, block, and bin must differ");
        return 0U;
    }
    (void)snprintf(buf, sizeof(buf), "%s sig %u", name, (unsigned)sig);
    uart_write_line(buf);
    return 1U;
}

void pick_set_claw(uint8_t sig)
{
    (void)assign_sig(&claw_sig, sig, "claw");
}

void pick_set_block(uint8_t sig)
{
    (void)assign_sig(&block_sig, sig, "block");
}

void pick_set_bin(uint8_t sig)
{
    (void)assign_sig(&bin_sig, sig, "bin");
}

uint8_t pick_claw(void)
{
    return claw_sig;
}

void pick_set_tol(float px)
{
    char num[16];
    char buf[40];

    tol_px = px;
    fmt_tenth(num, sizeof(num), tol_px);
    (void)snprintf(buf, sizeof(buf), "tol %s px", num);
    uart_write_line(buf);
}

void pick_set_gain(float a, float b, float c, float d)
{
    char n0[16];
    char n1[16];
    char n2[16];
    char n3[16];
    char buf[80];

    gxx = a;
    gxy = b;
    gyx = c;
    gyy = d;
    fmt_tenth(n0, sizeof(n0), gxx);
    fmt_tenth(n1, sizeof(n1), gxy);
    fmt_tenth(n2, sizeof(n2), gyx);
    fmt_tenth(n3, sizeof(n3), gyy);
    (void)snprintf(buf, sizeof(buf), "gain %s %s %s %s mm/px", n0, n1, n2, n3);
    uart_write_line(buf);
}

void pick_set_down(float mm)
{
    down_mm = mm;
    echo_mm("down", down_mm);
}

void pick_set_lift(float mm)
{
    lift_mm = mm;
    echo_mm("lift", lift_mm);
}

void pick_set_drop(float dx_mm, float dy_mm)
{
    char nx[16];
    char ny[16];
    char buf[48];

    drop_dx = dx_mm;
    drop_dy = dy_mm;
    fmt_tenth(nx, sizeof(nx), drop_dx);
    fmt_tenth(ny, sizeof(ny), drop_dy);
    (void)snprintf(buf, sizeof(buf), "drop %s %s mm", nx, ny);
    uart_write_line(buf);
}

void pick_set_clear(float mm)
{
    clear_mm = mm;
    echo_mm("clear", clear_mm);
}

void pick_set_hold(uint32_t open, uint32_t close)
{
    char buf[48];

    open_ms = open;
    close_ms = close;
    (void)snprintf(buf, sizeof(buf), "hold open=%lums close=%lums",
                   (unsigned long)open_ms, (unsigned long)close_ms);
    uart_write_line(buf);
}

/* 0 = moved, 1 = failed (already printed), 2 = smaller than one pulse. */
static int move_level(float dx, float dy)
{
    motion_result_t result = motion_level_xy(dx, dy, step_abort);

    if (result == MOTION_ABORTED)
    {
        uart_write_line("stopped");
        return 1;
    }
    if (result == MOTION_TOO_SMALL)
    {
        return 2;
    }
    if (result != MOTION_OK)
    {
        uart_write_line(motion_result_text(result));
        return 1;
    }
    return 0;
}

static uint8_t move_up(float mm)
{
    motion_result_t result;

    if (mm == 0.0f)
    {
        return 0U;
    }
    result = motion_level_z(mm, step_abort);
    if (result == MOTION_ABORTED)
    {
        uart_write_line("stopped");
        return 1U;
    }
    if (result != MOTION_OK)
    {
        uart_write_line(motion_result_text(result));
        return 1U;
    }
    return 0U;
}

void pick_step(float du, float dv, motor_abort_fn abort_fn)
{
    float dx;
    float dy;

    user_abort = abort_fn;
    if (drivers_on() == 0U)
    {
        uart_write_line("enable the drivers first (en)");
        return;
    }
    dx = clampf((gxx * du) + (gxy * dv), MAX_STEP_MM);
    dy = clampf((gyx * du) + (gyy * dv), MAX_STEP_MM);
    {
        int moved = move_level(dx, dy);

        if (moved == 2)
        {
            uart_write_line(motion_result_text(MOTION_TOO_SMALL));
        }
        else if (moved == 0)
        {
            uart_write_line("tracked xyz unchanged; type zero if this hang is the new start");
        }
    }
}

void pick_pulse(uint8_t which, motor_abort_fn abort_fn)
{
    uint8_t stopped;

    user_abort = abort_fn;
    if (which == 1U)
    {
        stopped = hold(ps2_claw_close, close_ms);
    }
    else if (which == 2U)
    {
        stopped = hold(ps2_claw_release, open_ms);
    }
    else
    {
        stopped = hold(ps2_claw_open, open_ms);
    }
    claws_low();
    if (stopped != 0U)
    {
        uart_write_line("stopped");
    }
}

/* 0 = centers within tol. 1 = failed; the reason is already printed.
 * The target pixel is the first sighting. The claw pixel is the latest
 * line that actually contains it. A missed claw line waits for the next. */
static uint8_t align_to(uint8_t sig, const char *role)
{
    float traveled = 0.0f;
    uint32_t step = 0U;
    uint32_t misses = 0U;
    uint32_t mark_age = 0xFFFFFFFFU;
    char buf[96];
    char nx[16];
    char ny[16];
    float limit = tol_px * tol_px;

    while (step < MAX_STEPS)
    {
        const cam_blob_t *claw;
        uint8_t tx;
        uint8_t ty;
        uint32_t age;
        uint8_t fresh;
        int eu;
        int ev;
        float dx;
        float dy;
        float used;
        float mag2;

        if (step_abort() != 0U)
        {
            uart_write_line("stopped");
            return 1U;
        }
        fresh = (uint8_t)((cam_link_valid() != 0U) &&
                          (cam_link_age_ms() <= LINK_STALE_MS));
        age = cam_link_age_ms();
        if ((fresh != 0U) && (mark_age != 0xFFFFFFFFU) && (age >= mark_age))
        {
            XMC_Delay(20U);
            continue;
        }
        if (fresh == 0U)
        {
            mark_age = 0xFFFFFFFFU;
            misses++;
            if (misses >= SIGHT_MISS_LIMIT)
            {
                if (cam_link_valid() == 0U)
                {
                    uart_write_line("no cam line yet");
                }
                else
                {
                    uart_write_line("cam link is stale");
                }
                return 1U;
            }
            XMC_Delay(100U);
            continue;
        }
        mark_age = age;
        take_fixed_sights();
        if (fixed_px(sig, &tx, &ty) == 0U)
        {
            misses++;
            if (misses >= SIGHT_MISS_LIMIT)
            {
                (void)snprintf(buf, sizeof(buf), "missing %s", role);
                uart_write_line(buf);
                return 1U;
            }
            continue;
        }
        claw = cam_link_blob(claw_sig);
        if ((claw == 0) || (claw->seen == 0U))
        {
            misses++;
            if (misses >= SIGHT_MISS_LIMIT)
            {
                uart_write_line("missing claw");
                return 1U;
            }
            continue;
        }
        misses = 0U;
        eu = (int)tx - (int)claw->x;
        ev = (int)ty - (int)claw->y;
        mag2 = ((float)eu * (float)eu) + ((float)ev * (float)ev);
        if (mag2 <= limit)
        {
            return 0U;
        }
        dx = clampf((gxx * (float)eu) + (gxy * (float)ev), MAX_STEP_MM);
        dy = clampf((gyx * (float)eu) + (gyy * (float)ev), MAX_STEP_MM);
        used = absf(dx) + absf(dy);
        if ((traveled + used) > TRAVEL_CAP_MM)
        {
            uart_write_line("travel cap; stopped before the centers matched");
            return 1U;
        }
        fmt_tenth(nx, sizeof(nx), dx);
        fmt_tenth(ny, sizeof(ny), dy);
        (void)snprintf(buf, sizeof(buf), "align dx=%s dy=%s err=(%d,%d)", nx, ny, eu, ev);
        uart_write_line(buf);
        mark_age = 0xFFFFFFFFU;
        {
            int moved = move_level(dx, dy);

            if (moved == 2)
            {
                uart_write_line(motion_result_text(MOTION_TOO_SMALL));
            }
            if (moved != 0)
            {
                return 1U;
            }
        }
        traveled += used;
        step++;
    }
    uart_write_line("not aligned");
    return 1U;
}

/* Hold OPEN through the descent. A short drop keeps the wire high until open_ms. */
static uint8_t open_through_down(void)
{
    uint32_t start;
    uint32_t elapsed;

    time_init();
    ps2_claw_open(1U);
    start = time_ms();
    if (move_up(-down_mm) != 0U)
    {
        return 1U;
    }
    elapsed = time_ms() - start;
    if (elapsed < open_ms)
    {
        if (hold(ps2_claw_open, open_ms - elapsed) != 0U)
        {
            uart_write_line("stopped");
            return 1U;
        }
    }
    else
    {
        ps2_claw_open(0U);
    }
    return 0U;
}

void pick_run(motor_abort_fn abort_fn)
{
    user_abort = abort_fn;
    if (sigs_differ() == 0U)
    {
        uart_write_line("claw, block, and bin must differ");
        return;
    }
    if (drivers_on() == 0U)
    {
        uart_write_line("enable the drivers first (en)");
        return;
    }
    forget_sights();
    if (align_to(block_sig, "block") != 0U)
    {
        claws_low();
        return;
    }
    uart_write_line("on block");
    if (open_through_down() != 0U)
    {
        claws_low();
        return;
    }
    if (hold(ps2_claw_close, close_ms) != 0U)
    {
        claws_low();
        uart_write_line("stopped");
        return;
    }
    if (move_up(lift_mm) != 0U)
    {
        claws_low();
        return;
    }
    if (align_to(bin_sig, "bin") != 0U)
    {
        claws_low();
        return;
    }
    uart_write_line("on bin");
    if (hold(ps2_claw_open, open_ms) != 0U)
    {
        claws_low();
        uart_write_line("stopped");
        return;
    }
    if (move_up(clear_mm) != 0U)
    {
        claws_low();
        return;
    }
    claws_low();
    uart_write_line("pick done");
    uart_write_line("tracked xyz unchanged; type zero if this hang is the new start");
}
