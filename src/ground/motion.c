#include "motion.h"
#include "board.h"
#include "calib.h"
#include "uart.h"

#include <stdio.h>
#include <string.h>

/* New load, hole centers from the STL: 110 mm apart both ways.
 * Hooks are half of that from the center. */
#define HOOK_X_MM 55.0f
#define HOOK_Y_MM 55.0f

/* Pulley bolts, measured in cm. Width is A–Z and X–Y, both 33 cm.
 * Depth is X–A and Y–Z, both 40 cm.
 * High is the vertical drop from the pulley bolt to the hole at zero, about 10 cm. */
#define FRAME_WIDTH_MM 330.0f
#define FRAME_DEPTH_MM 400.0f
#define FRAME_HIGH_MM  100.0f

typedef struct {
    float x;
    float y;
    float z;
    float width;
    float depth;
    float high;
    int8_t sign_x[MOTOR_COUNT];
    int8_t sign_y[MOTOR_COUNT];
} motion_t;

static motion_t pose;

static float sqrt_f(float v)
{
    float guess;
    uint32_t i;

    if (v <= 0.0f)
    {
        return 0.0f;
    }
    guess = (v > 1.0f) ? (v * 0.5f) : 1.0f;
    for (i = 0U; i < 24U; ++i)
    {
        guess = 0.5f * (guess + (v / guess));
    }
    return guess;
}

static void fmt_mm(char *out, size_t n, float v)
{
    int32_t milli;
    int neg = 0;

    if (v < 0.0f)
    {
        neg = 1;
        v = -v;
    }
    milli = (int32_t)((v * 1000.0f) + 0.5f);
    if (neg != 0)
    {
        (void)snprintf(out, n, "-%ld.%03ld", (long)(milli / 1000), (long)(milli % 1000));
    }
    else
    {
        (void)snprintf(out, n, "%ld.%03ld", (long)(milli / 1000), (long)(milli % 1000));
    }
}

static float cable_len(motor_id_t id, float x, float y, float z)
{
    float ax = (float)pose.sign_x[id] * pose.width * 0.5f;
    float ay = (float)pose.sign_y[id] * pose.depth * 0.5f;
    float px = x + ((float)pose.sign_x[id] * HOOK_X_MM);
    float py = y + ((float)pose.sign_y[id] * HOOK_Y_MM);
    float dx = ax - px;
    float dy = ay - py;
    float dz = pose.high - z;
    return sqrt_f((dx * dx) + (dy * dy) + (dz * dz));
}

static uint8_t pose_inside(float x, float y, float z)
{
    /* Hooks sit inside the anchors. Keep the center inside the room. */
    float limit_x = (pose.width * 0.5f) - HOOK_X_MM;
    float limit_y = (pose.depth * 0.5f) - HOOK_Y_MM;

    if ((z < -2000.0f) || (z > (pose.high - 10.0f)))
    {
        return 0U;
    }
    if ((x < -limit_x) || (x > limit_x) || (y < -limit_y) || (y > limit_y))
    {
        return 0U;
    }
    return 1U;
}

static uint8_t corners_unique(void)
{
    uint32_t i;
    uint32_t j;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        for (j = i + 1U; j < (uint32_t)MOTOR_COUNT; ++j)
        {
            if ((pose.sign_x[i] == pose.sign_x[j]) && (pose.sign_y[i] == pose.sign_y[j]))
            {
                return 0U;
            }
        }
    }
    return 1U;
}

static int32_t mm_to_pulses(motor_id_t id, float mm)
{
    float scale = calib_get_mm_per_pulse(id);
    float pulses;

    if (scale <= 0.0f)
    {
        return 0;
    }
    pulses = mm / scale;
    if (pulses >= 0.0f)
    {
        return (int32_t)(pulses + 0.5f);
    }
    return (int32_t)(pulses - 0.5f);
}

static void print_move(const float mm[MOTOR_COUNT], const int32_t done[MOTOR_COUNT], uint8_t aborted)
{
    char buf[160];
    char nx[16];
    char ny[16];
    char nz[16];
    char na[16];

    fmt_mm(nx, sizeof(nx), mm[MOTOR_X]);
    fmt_mm(ny, sizeof(ny), mm[MOTOR_Y]);
    fmt_mm(nz, sizeof(nz), mm[MOTOR_Z]);
    fmt_mm(na, sizeof(na), mm[MOTOR_A]);
    (void)snprintf(buf, sizeof(buf),
                   "reel mm x=%s y=%s z=%s a=%s",
                   nx, ny, nz, na);
    uart_write_line(buf);

    (void)snprintf(buf, sizeof(buf),
                   "pulses x=%ld y=%ld z=%ld a=%ld aborted=%u",
                   (long)done[MOTOR_X],
                   (long)done[MOTOR_Y],
                   (long)done[MOTOR_Z],
                   (long)done[MOTOR_A],
                   (unsigned)aborted);
    uart_write_line(buf);
}

static motion_result_t move_cables(const float mm[MOTOR_COUNT],
                                   motor_abort_fn abort_fn,
                                   uint8_t *aborted_out,
                                   uint8_t quiet)
{
    int32_t counts[MOTOR_COUNT];
    int32_t done[MOTOR_COUNT];
    uint8_t aborted = 0U;
    uint32_t i;
    uint8_t any = 0U;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        if (calib_get_mm_per_pulse((motor_id_t)i) <= 0.0f)
        {
            return MOTION_NO_SCALE;
        }
        counts[i] = mm_to_pulses((motor_id_t)i, mm[i]);
        if (counts[i] != 0)
        {
            any = 1U;
        }
        if ((counts[i] > (int32_t)PULSE_MAX) || (counts[i] < -(int32_t)PULSE_MAX))
        {
            return MOTION_TOO_FAR;
        }
    }
    if (any == 0U)
    {
        return MOTION_TOO_SMALL;
    }
    if (motor_move_together(counts, done, &aborted, abort_fn) == 0U)
    {
        return MOTION_TOO_FAR;
    }
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        float scale = calib_get_mm_per_pulse((motor_id_t)i);
        if ((scale > 0.0f) && (done[i] != 0))
        {
            motion_note_reel((motor_id_t)i, (float)done[i] * scale);
        }
    }
    if (quiet == 0U)
    {
        print_move(mm, done, aborted);
    }
    if (aborted_out != 0)
    {
        *aborted_out = aborted;
    }
    if (aborted != 0U)
    {
        return MOTION_ABORTED;
    }
    return MOTION_OK;
}

void motion_init(void)
{
    pose.x = 0.0f;
    pose.y = 0.0f;
    pose.z = 0.0f;
    pose.width = FRAME_WIDTH_MM;
    pose.depth = FRAME_DEPTH_MM;
    pose.high = FRAME_HIGH_MM;
    /* Shield sockets, clockwise from the +X +Y anchor. */
    pose.sign_x[MOTOR_X] = 1;
    pose.sign_y[MOTOR_X] = 1;
    pose.sign_x[MOTOR_Y] = -1;
    pose.sign_y[MOTOR_Y] = 1;
    pose.sign_x[MOTOR_Z] = -1;
    pose.sign_y[MOTOR_Z] = -1;
    pose.sign_x[MOTOR_A] = 1;
    pose.sign_y[MOTOR_A] = -1;
}

void motion_zero(void)
{
    pose.x = 0.0f;
    pose.y = 0.0f;
    pose.z = 0.0f;
}

void motion_note_reel(motor_id_t id, float reel_mm)
{
    float drop;
    float len;
    float sens;

    if ((uint32_t)id >= (uint32_t)MOTOR_COUNT)
    {
        return;
    }
    if ((reel_mm > -0.00001f) && (reel_mm < 0.00001f))
    {
        return;
    }
    /* Winding cable in raises the load. Split by four so a level
     * lift, which reels every motor, is counted once. */
    drop = pose.high - pose.z;
    if (drop < 5.0f)
    {
        drop = 5.0f;
    }
    len = cable_len(id, pose.x, pose.y, pose.z);
    if (len < 1.0f)
    {
        len = 1.0f;
    }
    sens = drop / len;
    if (sens < 0.05f)
    {
        sens = 0.05f;
    }
    pose.z += (reel_mm / sens) / (float)MOTOR_COUNT;
}

float motion_z(void)
{
    return pose.z;
}

void motion_print_pos(void)
{
    char buf[96];
    char nx[16];
    char ny[16];
    char nz[16];

    fmt_mm(nx, sizeof(nx), pose.x);
    fmt_mm(ny, sizeof(ny), pose.y);
    fmt_mm(nz, sizeof(nz), pose.z);
    (void)snprintf(buf, sizeof(buf), "pos x=%s y=%s z=%s", nx, ny, nz);
    uart_write_line(buf);
}

void motion_print(void)
{
    char buf[128];
    char nw[16];
    char nd[16];
    char nh[16];
    char corner[8];
    uint32_t i;

    motion_print_pos();
    fmt_mm(nw, sizeof(nw), pose.width);
    fmt_mm(nd, sizeof(nd), pose.depth);
    fmt_mm(nh, sizeof(nh), pose.high);
    (void)snprintf(buf, sizeof(buf), "frame width=%s depth=%s high=%s", nw, nd, nh);
    uart_write_line(buf);

    buf[0] = '\0';
    (void)snprintf(buf, sizeof(buf), "corner");
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        char piece[24];
        (void)snprintf(corner, sizeof(corner), "%c%c",
                       (pose.sign_x[i] > 0) ? '+' : '-',
                       (pose.sign_y[i] > 0) ? '+' : '-');
        (void)snprintf(piece, sizeof(piece), " %s=%s", motor_name((motor_id_t)i), corner);
        (void)strncat(buf, piece, sizeof(buf) - strlen(buf) - 1U);
    }
    uart_write_line(buf);

    (void)snprintf(buf, sizeof(buf),
                   "reel x=%u y=%u z=%u a=%u  (dir level that winds the spool in)",
                   (unsigned)motor_get_reel_dir(MOTOR_X),
                   (unsigned)motor_get_reel_dir(MOTOR_Y),
                   (unsigned)motor_get_reel_dir(MOTOR_Z),
                   (unsigned)motor_get_reel_dir(MOTOR_A));
    uart_write_line(buf);
}

uint8_t motion_set_frame(float width_mm, float depth_mm, float high_mm)
{
    if ((width_mm < 10.0f) || (depth_mm < 10.0f) || (high_mm < 30.0f))
    {
        return 0U;
    }
    pose.width = width_mm;
    pose.depth = depth_mm;
    pose.high = high_mm;
    return 1U;
}

uint8_t motion_set_corner(motor_id_t id, int8_t sign_x, int8_t sign_y)
{
    int8_t old_x;
    int8_t old_y;
    uint32_t i;

    if (((uint32_t)id >= (uint32_t)MOTOR_COUNT) ||
        ((sign_x != 1) && (sign_x != -1)) ||
        ((sign_y != 1) && (sign_y != -1)))
    {
        return 0U;
    }

    old_x = pose.sign_x[id];
    old_y = pose.sign_y[id];
    pose.sign_x[id] = sign_x;
    pose.sign_y[id] = sign_y;
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        if ((i != (uint32_t)id) &&
            (pose.sign_x[i] == sign_x) &&
            (pose.sign_y[i] == sign_y))
        {
            pose.sign_x[id] = old_x;
            pose.sign_y[id] = old_y;
            return 0U;
        }
    }
    return 1U;
}

static motion_result_t orient_cables(const float mm[MOTOR_COUNT], motor_abort_fn abort_fn, const char *what)
{
    motion_result_t result;

    uart_write_line(what);
    result = move_cables(mm, abort_fn, 0, 0);
    if (result == MOTION_OK)
    {
        uart_write_line("tracked xyz unchanged; type zero once it is level");
    }
    return result;
}

motion_result_t motion_tilt(char axis, float mm, motor_abort_fn abort_fn)
{
    float cables[MOTOR_COUNT];
    char buf[64];
    char num[16];
    uint32_t i;
    int use_x;

    if ((axis != 'x') && (axis != 'X') && (axis != 'y') && (axis != 'Y'))
    {
        return MOTION_BAD_CORNER;
    }
    if (corners_unique() == 0U)
    {
        return MOTION_BAD_CORNER;
    }
    use_x = ((axis == 'x') || (axis == 'X')) ? 1 : 0;
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        float sign = use_x ? (float)pose.sign_x[i] : (float)pose.sign_y[i];
        cables[i] = sign * (mm * 0.5f);
    }
    fmt_mm(num, sizeof(num), mm);
    if (use_x != 0)
    {
        (void)snprintf(buf, sizeof(buf), "tilt x %s  raises the +X edge", num);
    }
    else
    {
        (void)snprintf(buf, sizeof(buf), "tilt y %s  raises the +Y edge", num);
    }
    return orient_cables(cables, abort_fn, buf);
}

motion_result_t motion_twist(float mm, motor_abort_fn abort_fn)
{
    float cables[MOTOR_COUNT];
    char buf[64];
    char num[16];
    uint32_t i;

    if (corners_unique() == 0U)
    {
        return MOTION_BAD_CORNER;
    }
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        float diagonal = (float)pose.sign_x[i] * (float)pose.sign_y[i];
        cables[i] = diagonal * (mm * 0.5f);
    }
    fmt_mm(num, sizeof(num), mm);
    (void)snprintf(buf, sizeof(buf), "twist %s  turns the plate", num);
    return orient_cables(cables, abort_fn, buf);
}

motion_result_t motion_cables(const float mm[MOTOR_COUNT], motor_abort_fn abort_fn)
{
    motion_result_t result = move_cables(mm, abort_fn, 0, 0);
    if (result == MOTION_OK)
    {
        uart_write_line("tracked xyz unchanged");
    }
    return result;
}

motion_result_t motion_level_xy(float dx_mm, float dy_mm, motor_abort_fn abort_fn)
{
    /* Bench vectors from the level opposite-corner pairs.
     * One unit of the X-pulley pattern is about +2.5 mm X and +2.0 mm Y.
     * One unit of the A-pulley pattern is about +2.5 mm X and -2.0 mm Y.
     * Run them as two commands. One summed command is the slide that tilts. */
    const float vx = 2.5f;
    const float vy = 2.0f;
    const float cable = 2.7f;
    float a = 0.5f * ((dx_mm / vx) + (dy_mm / vy));
    float b = 0.5f * ((dx_mm / vx) - (dy_mm / vy));
    float toward_x[MOTOR_COUNT];
    float toward_a[MOTOR_COUNT];
    motion_result_t first;
    motion_result_t second;

    toward_x[MOTOR_X] = a * cable;
    toward_x[MOTOR_Y] = 0.0f;
    toward_x[MOTOR_Z] = a * -cable;
    toward_x[MOTOR_A] = 0.0f;
    toward_a[MOTOR_X] = 0.0f;
    toward_a[MOTOR_Y] = b * -cable;
    toward_a[MOTOR_Z] = 0.0f;
    toward_a[MOTOR_A] = b * cable;

    first = move_cables(toward_x, abort_fn, 0, 1U);
    if ((first != MOTION_OK) && (first != MOTION_TOO_SMALL))
    {
        return first;
    }
    second = move_cables(toward_a, abort_fn, 0, 1U);
    if ((second != MOTION_OK) && (second != MOTION_TOO_SMALL))
    {
        return second;
    }
    if ((first == MOTION_TOO_SMALL) && (second == MOTION_TOO_SMALL))
    {
        return MOTION_TOO_SMALL;
    }
    return MOTION_OK;
}

motion_result_t motion_level_z(float up_mm, motor_abort_fn abort_fn)
{
    float mm[MOTOR_COUNT];
    uint32_t i;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        mm[i] = up_mm;
    }
    return move_cables(mm, abort_fn, 0, 1U);
}

motion_result_t motion_xyz(float dx_mm, float dy_mm, float dz_mm, motor_abort_fn abort_fn)
{
    float target_x = pose.x + dx_mm;
    float target_y = pose.y + dy_mm;
    float target_z = pose.z + dz_mm;
    float mm[MOTOR_COUNT];
    int32_t counts[MOTOR_COUNT];
    int32_t done[MOTOR_COUNT];
    uint8_t aborted = 0U;
    uint32_t i;
    uint32_t biggest = 0U;
    uint8_t any = 0U;
    char buf[96];
    char nx[16];
    char ny[16];
    char nz[16];

    if (corners_unique() == 0U)
    {
        return MOTION_BAD_CORNER;
    }
    if (pose_inside(target_x, target_y, target_z) == 0U)
    {
        return MOTION_OUTSIDE;
    }

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        float now = cable_len((motor_id_t)i, pose.x, pose.y, pose.z);
        float next = cable_len((motor_id_t)i, target_x, target_y, target_z);
        if (calib_get_mm_per_pulse((motor_id_t)i) <= 0.0f)
        {
            return MOTION_NO_SCALE;
        }
        /* Positive reel mm winds the spool tighter. Up shortens every cable. */
        mm[i] = now - next;
        counts[i] = mm_to_pulses((motor_id_t)i, mm[i]);
        if (counts[i] != 0)
        {
            any = 1U;
        }
        if ((counts[i] > (int32_t)PULSE_MAX) || (counts[i] < -(int32_t)PULSE_MAX))
        {
            return MOTION_TOO_FAR;
        }
        if ((uint32_t)((counts[i] < 0) ? -counts[i] : counts[i]) >
            (uint32_t)((counts[biggest] < 0) ? -counts[biggest] : counts[biggest]))
        {
            biggest = i;
        }
    }

    fmt_mm(nx, sizeof(nx), dx_mm);
    fmt_mm(ny, sizeof(ny), dy_mm);
    fmt_mm(nz, sizeof(nz), dz_mm);
    (void)snprintf(buf, sizeof(buf), "xyz dx=%s dy=%s dz=%s", nx, ny, nz);
    uart_write_line(buf);

    if (any == 0U)
    {
        return MOTION_TOO_SMALL;
    }
    if (motor_move_together(counts, done, &aborted, abort_fn) == 0U)
    {
        return MOTION_TOO_FAR;
    }
    print_move(mm, done, aborted);

    if (aborted == 0U)
    {
        pose.x = target_x;
        pose.y = target_y;
        pose.z = target_z;
    }
    else
    {
        int32_t want = counts[biggest];
        int32_t got = done[biggest];
        float frac = 0.0f;
        if (want < 0)
        {
            want = -want;
        }
        if (got < 0)
        {
            got = -got;
        }
        if (want > 0)
        {
            frac = (float)got / (float)want;
        }
        pose.x += dx_mm * frac;
        pose.y += dy_mm * frac;
        pose.z += dz_mm * frac;
    }
    motion_print_pos();
    return MOTION_OK;
}

const char *motion_result_text(motion_result_t result)
{
    switch (result)
    {
    case MOTION_OK:
        return "ok";
    case MOTION_NO_SCALE:
        return "set scale on x y z and a first";
    case MOTION_TOO_FAR:
        return "one cable needs more than 50000 pulses; use a shorter move";
    case MOTION_OUTSIDE:
        return "target is outside the frame; shorten the move or set frame";
    case MOTION_BAD_CORNER:
        return "two motors share a corner; set corner";
    case MOTION_TOO_SMALL:
        return "move is smaller than one pulse";
    case MOTION_BAD_FRAME:
        return "frame needs width>=10 depth>=10 high>=30";
    case MOTION_ABORTED:
        return "stopped";
    default:
        return "motion error";
    }
}
