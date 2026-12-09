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
/* One bad claw frame is skipped. This many new lines in a row ends the pick. */
#define SIGHT_MISS_LIMIT 10U
/* No complete camera line for this long ends the pick. */
#define QUIET_MS         1500U
#define INCH_MM          25.4f

static uint8_t claw_sig = 3U;
static uint8_t block_sig = 1U;
static uint8_t bin_sig = 2U;
static float tol_px = 4.0f;
/* Pixel +x/+y walked the load the wrong way on the bench. */
static float gxx = -0.15f;
static float gxy = 0.0f;
static float gyx = 0.0f;
static float gyy = -0.15f;
/* 9 inches of cable on all four spools. Down before the close, then back up. */
static float down_mm = 9.0f * INCH_MM;
static float lift_mm = 9.0f * INCH_MM;
/* Optional fixed aim, in floor inches. Default is none. The 1 cm
 * past-the-block shift is applied along the direction of travel. */
static float off_x_in = 0.0f;
static float off_y_in = 0.0f;
static float carry_z;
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

static uint8_t take_sight(uint8_t *have, uint8_t *px, uint8_t *py,
                          const cam_blob_t *blob, const char *name)
{
    char buf[48];

    if ((blob == 0) || (*have != 0U) || (blob->seen == 0U))
    {
        return 0U;
    }
    *have = 1U;
    *px = blob->x;
    *py = blob->y;
    (void)snprintf(buf, sizeof(buf), "%s saved px=(%u,%u)",
                   name, (unsigned)*px, (unsigned)*py);
    uart_write_line(buf);
    return 1U;
}

/* Block and bin stay where they were first seen. The claw is not saved. */
static void take_fixed_sights(void)
{
    char nx[16];
    char ny[16];
    char buf[64];

    if (take_sight(&block_have, &block_px, &block_py,
                   cam_link_blob(block_sig), "block") != 0U)
    {
        if ((off_x_in != 0.0f) || (off_y_in != 0.0f))
        {
            fmt_tenth(nx, sizeof(nx), off_x_in);
            fmt_tenth(ny, sizeof(ny), off_y_in);
            (void)snprintf(buf, sizeof(buf), "block aim %s %s in past center", nx, ny);
            uart_write_line(buf);
        }
    }
    take_sight(&bin_have, &bin_px, &bin_py,
               cam_link_blob(bin_sig), "bin");
}

static uint8_t fixed_px(uint8_t sig, uint8_t *x, uint8_t *y)
{
    if ((sig == block_sig) && (block_have != 0U))
    {
        /* X->A is +5.15 image y per floor inch. X->Y is +4.9 image x. */
        float ax = (float)block_px + (off_y_in * 4.9f);
        float ay = (float)block_py + (off_x_in * 5.15f) + (off_y_in * 0.15f);

        if (ax < 0.0f)
        {
            ax = 0.0f;
        }
        if (ay < 0.0f)
        {
            ay = 0.0f;
        }
        if (ax > 255.0f)
        {
            ax = 255.0f;
        }
        if (ay > 255.0f)
        {
            ay = 255.0f;
        }
        *x = (uint8_t)(ax + 0.5f);
        *y = (uint8_t)(ay + 0.5f);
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

void pick_set_off(float x_in, float y_in)
{
    char nx[16];
    char ny[16];
    char buf[48];

    off_x_in = x_in;
    off_y_in = y_in;
    fmt_tenth(nx, sizeof(nx), off_x_in);
    fmt_tenth(ny, sizeof(ny), off_y_in);
    (void)snprintf(buf, sizeof(buf), "block offset %s %s in", nx, ny);
    uart_write_line(buf);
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

/* The commanded millimeters are G times the pixel error. After that move,
 * shift the claw pixel by G inverse so a missed frame still tracks it. */
static void coast_claw(float *x, float *y, float dx, float dy)
{
    float det = (gxx * gyy) - (gxy * gyx);
    float dcx;
    float dcy;

    if ((det < 0.0001f) && (det > -0.0001f))
    {
        return;
    }
    dcx = ((gyy * dx) - (gxy * dy)) / det;
    dcy = ((gxx * dy) - (gyx * dx)) / det;
    *x += dcx;
    *y += dcy;
    if (*x < 0.0f)
    {
        *x = 0.0f;
    }
    if (*y < 0.0f)
    {
        *y = 0.0f;
    }
    if (*x > 255.0f)
    {
        *x = 255.0f;
    }
    if (*y > 255.0f)
    {
        *y = 255.0f;
    }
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

/* Drain the camera UART while waiting. A blind delay overflows the 32-byte FIFO. */
static uint8_t pause_ms(uint32_t ms)
{
    while (ms > 0U)
    {
        uint32_t slice = (ms > 5U) ? 5U : ms;

        XMC_Delay(slice);
        ms -= slice;
        if (step_abort() != 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

#define CLAW_AVG 5U
/* 5 cm past the block, on each image axis, in the direction already traveled. */
#define PAST_CM          5.0f
#define PX_PER_IN_X      4.9f
#define PX_PER_IN_Y      5.15f

static int8_t approach_sign(float target, float claw)
{
    float d = target - claw;

    if (d > 0.5f)
    {
        return 1;
    }
    if (d < -0.5f)
    {
        return -1;
    }
    return 0;
}

/* Aim past the target on x and on y. Signs stay as they were
 * on the first sight, so the claw keeps going the same way. */
static void aim_past(float cm, const char *note,
                     float claw_x, float claw_y, uint8_t tx, uint8_t ty,
                     int8_t *sx, int8_t *sy, uint8_t *set,
                     float *aim_x, float *aim_y)
{
    float inches = cm / 2.54f;
    float ax;
    float ay;

    if (*set == 0U)
    {
        *sx = approach_sign((float)tx, claw_x);
        *sy = approach_sign((float)ty, claw_y);
        *set = 1U;
        uart_write_line(note);
    }
    ax = (float)tx + ((float)(*sx) * inches * PX_PER_IN_X);
    ay = (float)ty + ((float)(*sy) * inches * PX_PER_IN_Y);
    if (ax < 0.0f)
    {
        ax = 0.0f;
    }
    if (ay < 0.0f)
    {
        ay = 0.0f;
    }
    if (ax > 255.0f)
    {
        ax = 255.0f;
    }
    if (ay > 255.0f)
    {
        ay = 255.0f;
    }
    *aim_x = ax;
    *aim_y = ay;
}

static void claw_push(float *hx, float *hy, uint8_t *n, uint8_t *i, float x, float y)
{
    hx[*i] = x;
    hy[*i] = y;
    *i = (uint8_t)((*i + 1U) % CLAW_AVG);
    if (*n < CLAW_AVG)
    {
        *n = (uint8_t)(*n + 1U);
    }
}

static void claw_mean(const float *hx, const float *hy, uint8_t n, float *x, float *y)
{
    float sx = 0.0f;
    float sy = 0.0f;
    uint8_t k;

    if (n == 0U)
    {
        return;
    }
    for (k = 0U; k < n; ++k)
    {
        sx += hx[k];
        sy += hy[k];
    }
    *x = sx / (float)n;
    *y = sy / (float)n;
}

/* 0 = centers within tol. 1 = failed; the reason is already printed.
 * Block and bin pixels stay at the first sighting. The claw error is the
 * mean of the last five real sightings. A missed claw keeps that mean,
 * shifted by the step just commanded. */
static uint8_t align_to(uint8_t sig, const char *role)
{
    float traveled = 0.0f;
    float claw_x = 0.0f;
    float claw_y = 0.0f;
    float hist_x[CLAW_AVG];
    float hist_y[CLAW_AVG];
    uint8_t hist_n = 0U;
    uint8_t hist_i = 0U;
    uint32_t step = 0U;
    uint32_t claw_miss = 0U;
    uint32_t target_miss = 0U;
    uint32_t seen_lines = 0U;
    uint32_t quiet_ms = 0U;
    uint8_t have_claw = 0U;
    uint8_t claw_est = 0U;
    uint8_t used_line = 1U;
    int8_t past_sx = 0;
    int8_t past_sy = 0;
    uint8_t past_set = 0U;
    char buf[96];
    char nx[16];
    char ny[16];
    float limit = tol_px * tol_px;

    while (step < MAX_STEPS)
    {
        const cam_blob_t *claw;
        uint8_t tx;
        uint8_t ty;
        uint32_t lines;
        float eu;
        float ev;
        float dx;
        float dy;
        float used;
        float mag2;

        if (step_abort() != 0U)
        {
            uart_write_line("stopped");
            return 1U;
        }
        if (cam_link_valid() == 0U)
        {
            if (pause_ms(20U) != 0U)
            {
                uart_write_line("stopped");
                return 1U;
            }
            quiet_ms += 20U;
            if (quiet_ms >= QUIET_MS)
            {
                uart_write_line("no cam line yet");
                return 1U;
            }
            continue;
        }
        lines = cam_link_lines();
        if (lines != seen_lines)
        {
            seen_lines = lines;
            quiet_ms = 0U;
            used_line = 0U;
            take_fixed_sights();
            claw = cam_link_blob(claw_sig);
            if ((claw != 0) && (claw->seen != 0U))
            {
                have_claw = 1U;
                claw_est = 0U;
                claw_push(hist_x, hist_y, &hist_n, &hist_i,
                          (float)claw->x, (float)claw->y);
                claw_mean(hist_x, hist_y, hist_n, &claw_x, &claw_y);
                claw_miss = 0U;
            }
            else
            {
                claw_miss++;
                claw_est = have_claw;
            }
        }
        if (fixed_px(sig, &tx, &ty) == 0U)
        {
            if (used_line == 0U)
            {
                target_miss++;
                used_line = 1U;
            }
            if (target_miss >= SIGHT_MISS_LIMIT)
            {
                (void)snprintf(buf, sizeof(buf), "missing %s", role);
                uart_write_line(buf);
                return 1U;
            }
            if (pause_ms(20U) != 0U)
            {
                uart_write_line("stopped");
                return 1U;
            }
            quiet_ms += 20U;
            if (quiet_ms >= QUIET_MS)
            {
                uart_write_line("cam link is stale");
                return 1U;
            }
            continue;
        }
        if (have_claw == 0U)
        {
            if (claw_miss >= SIGHT_MISS_LIMIT)
            {
                uart_write_line("missing claw");
                return 1U;
            }
            if (pause_ms(20U) != 0U)
            {
                uart_write_line("stopped");
                return 1U;
            }
            quiet_ms += 20U;
            if (quiet_ms >= QUIET_MS)
            {
                uart_write_line("cam link is stale");
                return 1U;
            }
            continue;
        }
        if (used_line != 0U)
        {
            if (pause_ms(20U) != 0U)
            {
                uart_write_line("stopped");
                return 1U;
            }
            quiet_ms += 20U;
            if (quiet_ms >= QUIET_MS)
            {
                uart_write_line("cam link is stale");
                return 1U;
            }
            continue;
        }
        used_line = 1U;
        eu = (float)tx - claw_x;
        ev = (float)ty - claw_y;
        if (sig == block_sig)
        {
            float aim_x;
            float aim_y;

            aim_past(PAST_CM, "past block by 5 cm on x and y",
                     claw_x, claw_y, tx, ty, &past_sx, &past_sy, &past_set,
                     &aim_x, &aim_y);
            eu = aim_x - claw_x;
            ev = aim_y - claw_y;
        }
        else if (sig == bin_sig)
        {
            float aim_x;
            float aim_y;

            aim_past(8.0f, "past bin by 8 cm on x and y",
                     claw_x, claw_y, tx, ty, &past_sx, &past_sy, &past_set,
                     &aim_x, &aim_y);
            eu = aim_x - claw_x;
            ev = aim_y - claw_y;
        }
        mag2 = (eu * eu) + (ev * ev);
        if (mag2 <= limit)
        {
            return 0U;
        }
        dx = clampf((gxx * eu) + (gxy * ev), MAX_STEP_MM);
        dy = clampf((gyx * eu) + (gyy * ev), MAX_STEP_MM);
        used = absf(dx) + absf(dy);
        if ((traveled + used) > TRAVEL_CAP_MM)
        {
            uart_write_line("travel cap; stopped before the centers matched");
            return 1U;
        }
        fmt_tenth(nx, sizeof(nx), dx);
        fmt_tenth(ny, sizeof(ny), dy);
        (void)snprintf(buf, sizeof(buf), "align dx=%s dy=%s err=(%d,%d)%s",
                       nx, ny, (int)eu, (int)ev, (claw_est != 0U) ? " est" : "");
        uart_write_line(buf);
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
            {
                uint8_t k;

                for (k = 0U; k < hist_n; ++k)
                {
                    coast_claw(&hist_x[k], &hist_y[k], dx, dy);
                }
            }
            claw_mean(hist_x, hist_y, hist_n, &claw_x, &claw_y);
            claw_est = 1U;
        }
        traveled += used;
        step++;
    }
    uart_write_line("not aligned");
    return 1U;
}

/* xyz steps stay under the pulse cap. +dz is up. */
static uint8_t move_z_by(float dz)
{
    float sign;
    float left;

    sign = (dz >= 0.0f) ? 1.0f : -1.0f;
    left = absf(dz);
    while (left > 0.5f)
    {
        float step = (left > 40.0f) ? 40.0f : left;
        motion_result_t result = motion_xyz(0.0f, 0.0f, sign * step, step_abort);

        if (result == MOTION_TOO_SMALL)
        {
            return 0U;
        }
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
        left -= step;
    }
    return 0U;
}

/* Hold OPEN through the drop to 2 mm under z=0. A short drop keeps the wire high until open_ms. */
static uint8_t open_through_down(void)
{
    uint32_t start;
    uint32_t elapsed;
    float z;
    float target;

    time_init();
    carry_z = motion_z();
    ps2_claw_open(1U);
    start = time_ms();
    z = carry_z;
    /* Close 2 mm under the zero command, not at this height. */
    target = -2.0f;
    if (z > target + 0.5f)
    {
        char buf[56];
        char nz[16];

        fmt_tenth(nz, sizeof(nz), z);
        (void)snprintf(buf, sizeof(buf), "down to 2 mm under zero from z=%s", nz);
        uart_write_line(buf);
        if (move_z_by(target - z) != 0U)
        {
            return 1U;
        }
    }
    else if (z < target - 0.5f)
    {
        char buf[56];
        char nz[16];

        fmt_tenth(nz, sizeof(nz), z);
        (void)snprintf(buf, sizeof(buf), "up to 2 mm under zero from z=%s", nz);
        uart_write_line(buf);
        if (move_z_by(target - z) != 0U)
        {
            return 1U;
        }
    }
    else
    {
        uart_write_line("already 2 mm under zero; raise off that spot before pick");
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
    if (move_z_by((carry_z + 10.0f) - motion_z()) != 0U)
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
    if (move_z_by(clear_mm) != 0U)
    {
        claws_low();
        return;
    }
    claws_low();
    uart_write_line("pick done");
}
