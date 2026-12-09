#include "cli.h"
#include "board.h"
#include "uart.h"
#include "motor.h"
#include "calib.h"
#include "motion.h"
#include "cam_link.h"
#include "pick.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    const char *name;
    void (*handler)(int argc, char **argv);
    const char *help;
} cli_cmd_t;

static char line_buf[LINE_MAX];
static uint32_t line_len;

uint8_t cli_abort_poll(void)
{
    int c;

    cam_link_poll();
    c = uart_getc_nb();
    return ((c == 's') || (c == 'S') || (c == 0x03)) ? 1U : 0U;
}

static uint8_t parse_motor(const char *s, motor_id_t *id)
{
    if ((s == 0) || (s[0] == '\0') || (s[1] != '\0'))
    {
        return 0U;
    }
    switch (s[0])
    {
    case 'x':
    case 'X':
        *id = MOTOR_X;
        return 1U;
    case 'y':
    case 'Y':
        *id = MOTOR_Y;
        return 1U;
    case 'z':
    case 'Z':
        *id = MOTOR_Z;
        return 1U;
    case 'a':
    case 'A':
        *id = MOTOR_A;
        return 1U;
    default:
        return 0U;
    }
}

static void print_move_result(motor_id_t id, uint32_t done)
{
    char buf[96];
    (void)snprintf(buf, sizeof(buf),
                   "%s done pulses=%lu aborted=%u load_g=%lu emitted=%lu",
                   motor_name(id),
                   (unsigned long)done,
                   (unsigned)motor_was_aborted(id),
                   (unsigned long)calib_get_load(),
                   (unsigned long)motor_emitted(id));
    uart_write_line(buf);
}

void cli_print_status(void)
{
    char buf[96];
    uint32_t i;

    (void)snprintf(buf, sizeof(buf), "en=%u", (unsigned)motor_is_enabled(MOTOR_X));
    uart_write_line(buf);
    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        motor_id_t id = (motor_id_t)i;
        (void)snprintf(buf, sizeof(buf),
                       "%s dir=%u reel=%u micro=%lu us=%lu emitted=%lu",
                       motor_name(id),
                       (unsigned)motor_get_dir(id),
                       (unsigned)motor_get_reel_dir(id),
                       (unsigned long)motor_get_microstep(id),
                       (unsigned long)motor_get_pulse_high_us(id),
                       (unsigned long)motor_emitted(id));
        uart_write_line(buf);
    }
    calib_print();
    motion_print_pos();
}

static void cmd_help(int argc, char **argv);
static void cmd_status(int argc, char **argv);
static void cmd_en(int argc, char **argv);
static void cmd_dis(int argc, char **argv);
static void cmd_dir(int argc, char **argv);
static void cmd_rev(int argc, char **argv);
static void cmd_load(int argc, char **argv);
static void cmd_micro(int argc, char **argv);
static void cmd_us(int argc, char **argv);
static void cmd_move(int argc, char **argv);
static void cmd_turn(int argc, char **argv);
static void cmd_scale(int argc, char **argv);
static void cmd_go(int argc, char **argv);
static void cmd_cal(int argc, char **argv);
static void cmd_all(int argc, char **argv);
static void cmd_xyz(int argc, char **argv);
static void cmd_pos(int argc, char **argv);
static void cmd_zero(int argc, char **argv);
static void cmd_frame(int argc, char **argv);
static void cmd_corner(int argc, char **argv);
static void cmd_reel(int argc, char **argv);
static void cmd_in(int argc, char **argv);
static void cmd_out(int argc, char **argv);
static void cmd_tilt(int argc, char **argv);
static void cmd_twist(int argc, char **argv);
static void cmd_cam(int argc, char **argv);
static void cmd_claw(int argc, char **argv);
static void cmd_pick(int argc, char **argv);

static const cli_cmd_t cmds[] = {
    { "help",   cmd_help,   "this text" },
    { "?",      cmd_help,   "this text" },
    { "status", cmd_status, "print settings" },
    { "en",     cmd_en,     "enable all drivers (holding)" },
    { "dis",    cmd_dis,    "disable all (drops a hanging load)" },
    { "dir",    cmd_dir,    "dir <x|y|z|a> 0|1" },
    { "rev",    cmd_rev,    "rev <x|y|z|a>" },
    { "load",   cmd_load,   "load <grams>  log-only hanging mass" },
    { "micro",  cmd_micro,  "micro <x|y|z|a|all> <1|2|4|8|16>" },
    { "us",     cmd_us,     "us <x|y|z|a|all> <microseconds>" },
    { "move",   cmd_move,   "move <x|y|z|a> <n>" },
    { "turn",   cmd_turn,   "turn <x|y|z|a> <revs>" },
    { "scale",  cmd_scale,  "scale <x|y|z|a> <mm/pulse>" },
    { "go",     cmd_go,     "go <x|y|z|a> <mm>" },
    { "cal",    cmd_cal,    "cal <x|y|z|a> <start_mm> <end_mm>" },
    { "all",    cmd_all,    "all <x> <y> <z> <a>  + winds in, - pays out" },
    { "in",     cmd_in,     "in <x|y|z|a|all> <mm>  wind cable in" },
    { "out",    cmd_out,    "out <x|y|z|a|all> <mm>  pay cable out" },
    { "xyz",    cmd_xyz,    "xyz <dx> <dy> <dz> carrier mm, +z up" },
    { "pos",    cmd_pos,    "pose, frame, and which motor is which corner" },
    { "zero",   cmd_zero,   "call this spot x=0 y=0 z=0" },
    { "frame",  cmd_frame,  "frame <width> <depth> <high> mm" },
    { "corner", cmd_corner, "corner <x|y|z|a> <++|+-|-+|-->" },
    { "reel",   cmd_reel,   "reel <x|y|z|a> <0|1> dir level that winds in" },
    { "tilt",   cmd_tilt,   "tilt <x|y> <mm>  raise that edge" },
    { "twist",  cmd_twist,  "twist <mm>  turn the plate" },
    { "cam",    cmd_cam,    "cam [claw|block|bin|tol|gain|off|step|down|lift|drop|clear|hold]" },
    { "claw",   cmd_claw,   "claw <open|close|release>" },
    { "pick",   cmd_pick,   "pick  claw onto the block, then the bin" },
};

void cli_print_help(void)
{
    unsigned i;
    uart_write_line("Fetchr motors x y z a  (s during a move aborts, keeps holding)");
    for (i = 0U; i < (unsigned)(sizeof cmds / sizeof cmds[0]); ++i)
    {
        char buf[128];
        (void)snprintf(buf, sizeof(buf), "  %-8s %s", cmds[i].name, cmds[i].help);
        uart_write_line(buf);
    }
}

static void cmd_help(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    cli_print_help();
}

static void cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    cli_print_status();
}

static void cmd_en(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    motor_set_enabled(MOTOR_X, 1U);
    uart_write_line("enabled (all drivers holding)");
}

static void cmd_dis(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    motor_set_enabled(MOTOR_X, 0U);
    uart_write_line("disabled (no holding torque on any driver)");
}

static void cmd_dir(int argc, char **argv)
{
    motor_id_t id;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: dir <x|y|z|a> 0|1");
        return;
    }
    motor_set_dir(id, (uint8_t)(atoi(argv[2]) != 0));
    cli_print_status();
}

static void cmd_rev(int argc, char **argv)
{
    motor_id_t id;
    if ((argc < 2) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: rev <x|y|z|a>");
        return;
    }
    motor_toggle_dir(id);
    cli_print_status();
}

static void cmd_load(int argc, char **argv)
{
    if (argc < 2)
    {
        uart_write_line("usage: load <grams>");
        return;
    }
    calib_set_load((uint32_t)atoi(argv[1]));
    cli_print_status();
}

static void cmd_micro(int argc, char **argv)
{
    motor_id_t id;
    uint32_t micro;
    uint32_t i;
    if (argc < 3)
    {
        uart_write_line("usage: micro <x|y|z|a|all> <1|2|4|8|16>");
        return;
    }
    micro = (uint32_t)atoi(argv[2]);
    if (strcmp(argv[1], "all") == 0)
    {
        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            if (motor_set_microstep((motor_id_t)i, micro) == 0U)
            {
                uart_write_line("micro must be 1, 2, 4, 8, or 16");
                return;
            }
        }
        cli_print_status();
        return;
    }
    if (parse_motor(argv[1], &id) == 0U)
    {
        uart_write_line("usage: micro <x|y|z|a|all> <1|2|4|8|16>");
        return;
    }
    if (motor_set_microstep(id, micro) == 0U)
    {
        uart_write_line("micro must be 1, 2, 4, 8, or 16");
        return;
    }
    cli_print_status();
}

static void cmd_us(int argc, char **argv)
{
    motor_id_t id;
    uint32_t us;
    uint32_t i;
    if (argc < 3)
    {
        uart_write_line("usage: us <x|y|z|a|all> <microseconds>");
        return;
    }
    us = (uint32_t)atoi(argv[2]);
    if (strcmp(argv[1], "all") == 0)
    {
        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            if (motor_set_pulse_us((motor_id_t)i, us) == 0U)
            {
                uart_write_line("us must be >= 5");
                return;
            }
        }
        cli_print_status();
        return;
    }
    if (parse_motor(argv[1], &id) == 0U)
    {
        uart_write_line("usage: us <x|y|z|a|all> <microseconds>");
        return;
    }
    if (motor_set_pulse_us(id, us) == 0U)
    {
        uart_write_line("us must be >= 5");
        return;
    }
    cli_print_status();
}

static void cmd_move(int argc, char **argv)
{
    motor_id_t id;
    long n;
    uint32_t done;
    char buf[64];
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: move <x|y|z|a> <n>");
        return;
    }
    n = atol(argv[2]);
    if ((n <= 0) || ((uint32_t)n > PULSE_MAX))
    {
        uart_write_line("move 1..50000");
        return;
    }
    done = motor_move_pulses(id, (uint32_t)n, cli_abort_poll);
    print_move_result(id, done);
    (void)snprintf(buf, sizeof(buf), "then: cal %s <start_mm> <end_mm>", motor_name(id));
    uart_write_line(buf);
}

static void cmd_turn(int argc, char **argv)
{
    motor_id_t id;
    long revs;
    uint32_t done;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: turn <x|y|z|a> <revs>");
        return;
    }
    revs = atol(argv[2]);
    if (revs <= 0)
    {
        uart_write_line("turn <positive revs>");
        return;
    }
    done = motor_turn_revs(id, (uint32_t)revs, cli_abort_poll);
    if (done == 0U)
    {
        uart_write_line("too many pulses; lower revs or use move");
        return;
    }
    print_move_result(id, done);
}

static void cmd_scale(int argc, char **argv)
{
    motor_id_t id;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: scale <x|y|z|a> <mm/pulse>");
        return;
    }
    if (calib_set_scale(id, strtof(argv[2], NULL)) == 0U)
    {
        uart_write_line("scale must be > 0");
        return;
    }
    cli_print_status();
}

static void cmd_go(int argc, char **argv)
{
    motor_id_t id;
    float mm;
    uint32_t done;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: go <x|y|z|a> <mm>");
        return;
    }
    if (calib_get_mm_per_pulse(id) <= 0.0f)
    {
        uart_write_line("set scale or run cal first");
        return;
    }
    mm = strtof(argv[2], NULL);
    if (mm <= 0.0f)
    {
        uart_write_line("go <positive mm>");
        return;
    }
    done = motor_move_mm(id, mm, cli_abort_poll);
    if (done == 0U)
    {
        uart_write_line("go produced an out-of-range pulse count");
        return;
    }
    print_move_result(id, done);
}

static void cmd_cal(int argc, char **argv)
{
    motor_id_t id;
    float start_mm;
    float end_mm;
    char buf[96];
    if ((argc < 4) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: cal <x|y|z|a> <start_mm> <end_mm>");
        return;
    }
    if (calib_last_pulses(id) == 0U)
    {
        uart_write_line("run move or turn on that motor first");
        return;
    }
    start_mm = strtof(argv[2], NULL);
    end_mm = strtof(argv[3], NULL);
    if (calib_from_travel(id, start_mm, end_mm) == 0U)
    {
        uart_write_line("travel must be > 0");
        return;
    }
    {
        float travel = end_mm - start_mm;
        int32_t milli;
        if (travel < 0.0f)
        {
            travel = -travel;
        }
        milli = (int32_t)((travel * 1000.0f) + 0.5f);
        (void)snprintf(buf, sizeof(buf),
                       "%s saved %ld.%03ld mm / %lu pulses",
                       motor_name(id),
                       (long)(milli / 1000),
                       (long)(milli % 1000),
                       (unsigned long)calib_last_pulses(id));
    }
    uart_write_line(buf);
    cli_print_status();
}

static void report_motion(motion_result_t result)
{
    if (result != MOTION_OK)
    {
        uart_write_line(motion_result_text(result));
    }
}

static uint8_t parse_corner(const char *s, int8_t *sign_x, int8_t *sign_y)
{
    if ((s == 0) || (s[0] == '\0') || (s[1] == '\0') || (s[2] != '\0') ||
        ((s[0] != '+') && (s[0] != '-')) ||
        ((s[1] != '+') && (s[1] != '-')))
    {
        return 0U;
    }
    *sign_x = (s[0] == '+') ? 1 : -1;
    *sign_y = (s[1] == '+') ? 1 : -1;
    return 1U;
}

static void cmd_all(int argc, char **argv)
{
    float mm[MOTOR_COUNT];
    if (argc < 5)
    {
        uart_write_line("usage: all <x_mm> <y_mm> <z_mm> <a_mm>");
        uart_write_line("positive winds that spool in; negative pays it out");
        return;
    }
    mm[MOTOR_X] = strtof(argv[1], NULL);
    mm[MOTOR_Y] = strtof(argv[2], NULL);
    mm[MOTOR_Z] = strtof(argv[3], NULL);
    mm[MOTOR_A] = strtof(argv[4], NULL);
    report_motion(motion_cables(mm, cli_abort_poll));
}

static void cmd_xyz(int argc, char **argv)
{
    if (argc < 4)
    {
        uart_write_line("usage: xyz <dx_mm> <dy_mm> <dz_mm>");
        uart_write_line("+z is up. All four cables move together.");
        return;
    }
    report_motion(motion_xyz(strtof(argv[1], NULL),
                             strtof(argv[2], NULL),
                             strtof(argv[3], NULL),
                             cli_abort_poll));
}

static void cmd_pos(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    motion_print();
}

static void cmd_zero(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    motion_zero();
    uart_write_line("this spot is x=0 y=0 z=0");
    motion_print_pos();
}

static void cmd_frame(int argc, char **argv)
{
    if (argc < 4)
    {
        uart_write_line("usage: frame <width_mm> <depth_mm> <high_mm>");
        return;
    }
    if (motion_set_frame(strtof(argv[1], NULL), strtof(argv[2], NULL), strtof(argv[3], NULL)) == 0U)
    {
        uart_write_line(motion_result_text(MOTION_BAD_FRAME));
        return;
    }
    motion_print();
}

static void cmd_corner(int argc, char **argv)
{
    motor_id_t id;
    int8_t sign_x;
    int8_t sign_y;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U) ||
        (parse_corner(argv[2], &sign_x, &sign_y) == 0U))
    {
        uart_write_line("usage: corner <x|y|z|a> <++|+-|-+|-->");
        uart_write_line("first sign is X, second is Y. ++ is the +X +Y anchor");
        return;
    }
    if (motion_set_corner(id, sign_x, sign_y) == 0U)
    {
        uart_write_line("that corner is already used by another motor");
        return;
    }
    motion_print();
}

static void cmd_reel(int argc, char **argv)
{
    motor_id_t id;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: reel <x|y|z|a> <0|1>");
        return;
    }
    motor_set_reel_dir(id, (uint8_t)(atoi(argv[2]) != 0));
    cli_print_status();
}

static void reel_span(const char *which, float reel_mm)
{
    float mm[MOTOR_COUNT];
    motor_id_t id;
    uint32_t i;

    for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
    {
        mm[i] = 0.0f;
    }
    if (strcmp(which, "all") == 0)
    {
        for (i = 0U; i < (uint32_t)MOTOR_COUNT; ++i)
        {
            mm[i] = reel_mm;
        }
    }
    else if (parse_motor(which, &id) != 0U)
    {
        mm[id] = reel_mm;
    }
    else
    {
        uart_write_line("usage: in|out <x|y|z|a|all> <mm>");
        return;
    }
    report_motion(motion_cables(mm, cli_abort_poll));
}

static void cmd_in(int argc, char **argv)
{
    float mm;
    if (argc < 3)
    {
        uart_write_line("usage: in <x|y|z|a|all> <mm>");
        return;
    }
    mm = strtof(argv[2], NULL);
    if (mm <= 0.0f)
    {
        uart_write_line("mm must be > 0");
        return;
    }
    reel_span(argv[1], mm);
}

static void cmd_out(int argc, char **argv)
{
    float mm;
    if (argc < 3)
    {
        uart_write_line("usage: out <x|y|z|a|all> <mm>");
        return;
    }
    mm = strtof(argv[2], NULL);
    if (mm <= 0.0f)
    {
        uart_write_line("mm must be > 0");
        return;
    }
    reel_span(argv[1], -mm);
}

static void cmd_tilt(int argc, char **argv)
{
    char axis;
    if ((argc < 3) || (argv[1][1] != '\0'))
    {
        uart_write_line("usage: tilt <x|y> <mm>");
        uart_write_line("positive raises the + edge. both cables on that edge move together");
        return;
    }
    axis = argv[1][0];
    if ((axis != 'x') && (axis != 'X') && (axis != 'y') && (axis != 'Y'))
    {
        uart_write_line("usage: tilt <x|y> <mm>");
        return;
    }
    report_motion(motion_tilt(axis, strtof(argv[2], NULL), cli_abort_poll));
}

static void cmd_twist(int argc, char **argv)
{
    if (argc < 2)
    {
        uart_write_line("usage: twist <mm>");
        uart_write_line("turns the plate. the opposite sign turns it back");
        return;
    }
    report_motion(motion_twist(strtof(argv[1], NULL), cli_abort_poll));
}

static int split_args(char *line, char **argv, int max_argc)
{
    int argc = 0;
    char *p = line;

    while (*p != '\0')
    {
        while ((*p == ' ') || (*p == '\t'))
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
        if (argc >= max_argc)
        {
            break;
        }
        argv[argc++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
        {
            p++;
        }
        if (*p != '\0')
        {
            *p++ = '\0';
        }
    }
    return argc;
}

static uint8_t read_float(const char *s, float *out)
{
    char *end = 0;
    float value = strtof(s, &end);

    if ((s == 0) || (end == s) || (*end != '\0'))
    {
        return 0U;
    }
    *out = value;
    return 1U;
}

static void cmd_cam(int argc, char **argv)
{
    float a;
    float b;
    float c;
    float d;

    if (argc < 2)
    {
        cam_link_print();
        return;
    }
    if ((strcmp(argv[1], "claw") == 0) ||
        (strcmp(argv[1], "block") == 0) ||
        (strcmp(argv[1], "bin") == 0))
    {
        long sig;
        char *end = 0;

        if (argc != 3)
        {
            uart_write_line("usage: cam claw|block|bin <1-7>");
            return;
        }
        sig = strtol(argv[2], &end, 10);
        if ((end == argv[2]) || (*end != '\0') || (sig < 1) || (sig > 7))
        {
            uart_write_line("sig must be 1..7");
            return;
        }
        if (strcmp(argv[1], "claw") == 0)
        {
            pick_set_claw((uint8_t)sig);
        }
        else if (strcmp(argv[1], "block") == 0)
        {
            pick_set_block((uint8_t)sig);
        }
        else
        {
            pick_set_bin((uint8_t)sig);
        }
        return;
    }
    if (strcmp(argv[1], "tol") == 0)
    {
        if ((argc != 3) || (read_float(argv[2], &a) == 0U) || (a < 0.0f))
        {
            uart_write_line("usage: cam tol <pixels>");
            return;
        }
        pick_set_tol(a);
        return;
    }
    if (strcmp(argv[1], "gain") == 0)
    {
        if ((argc != 6) ||
            (read_float(argv[2], &a) == 0U) ||
            (read_float(argv[3], &b) == 0U) ||
            (read_float(argv[4], &c) == 0U) ||
            (read_float(argv[5], &d) == 0U))
        {
            uart_write_line("usage: cam gain <gxx> <gxy> <gyx> <gyy>");
            return;
        }
        pick_set_gain(a, b, c, d);
        return;
    }
    if (strcmp(argv[1], "off") == 0)
    {
        if ((argc != 4) ||
            (read_float(argv[2], &a) == 0U) ||
            (read_float(argv[3], &b) == 0U))
        {
            uart_write_line("usage: cam off <x_in> <y_in>");
            return;
        }
        pick_set_off(a, b);
        return;
    }
    if (strcmp(argv[1], "step") == 0)
    {
        if ((argc != 4) ||
            (read_float(argv[2], &a) == 0U) ||
            (read_float(argv[3], &b) == 0U))
        {
            uart_write_line("usage: cam step <du> <dv>");
            return;
        }
        pick_step(a, b, cli_abort_poll);
        return;
    }
    if ((strcmp(argv[1], "down") == 0) ||
        (strcmp(argv[1], "lift") == 0) ||
        (strcmp(argv[1], "clear") == 0))
    {
        if ((argc != 3) || (read_float(argv[2], &a) == 0U) || (a < 0.0f))
        {
            uart_write_line("usage: cam down|lift|clear <mm>");
            return;
        }
        if (strcmp(argv[1], "down") == 0)
        {
            pick_set_down(a);
        }
        else if (strcmp(argv[1], "lift") == 0)
        {
            pick_set_lift(a);
        }
        else
        {
            pick_set_clear(a);
        }
        return;
    }
    if (strcmp(argv[1], "drop") == 0)
    {
        if ((argc != 4) ||
            (read_float(argv[2], &a) == 0U) ||
            (read_float(argv[3], &b) == 0U))
        {
            uart_write_line("usage: cam drop <dx_mm> <dy_mm>");
            return;
        }
        pick_set_drop(a, b);
        return;
    }
    if (strcmp(argv[1], "hold") == 0)
    {
        char *end_a = 0;
        char *end_b = 0;
        unsigned long open_ms;
        unsigned long close_ms;

        if (argc != 4)
        {
            uart_write_line("usage: cam hold <open_ms> <close_ms>");
            return;
        }
        open_ms = strtoul(argv[2], &end_a, 10);
        close_ms = strtoul(argv[3], &end_b, 10);
        if ((end_a == argv[2]) || (*end_a != '\0') ||
            (end_b == argv[3]) || (*end_b != '\0') ||
            (open_ms == 0UL) || (close_ms == 0UL) ||
            (open_ms > 10000UL) || (close_ms > 10000UL))
        {
            uart_write_line("hold times are 1..10000 ms");
            return;
        }
        pick_set_hold((uint32_t)open_ms, (uint32_t)close_ms);
        return;
    }
    uart_write_line("usage: cam [claw|block|bin|tol|gain|off|step|down|lift|drop|clear|hold]");
}

static void cmd_claw(int argc, char **argv)
{
    uint8_t which;

    if (argc != 2)
    {
        uart_write_line("usage: claw <open|close|release>");
        return;
    }
    if (strcmp(argv[1], "open") == 0)
    {
        which = 0U;
    }
    else if (strcmp(argv[1], "close") == 0)
    {
        which = 1U;
    }
    else if (strcmp(argv[1], "release") == 0)
    {
        which = 2U;
    }
    else
    {
        uart_write_line("usage: claw <open|close|release>");
        return;
    }
    pick_pulse(which, cli_abort_poll);
}

static void cmd_pick(int argc, char **argv)
{
    (void)argv;
    if (argc != 1)
    {
        uart_write_line("usage: pick");
        return;
    }
    pick_run(cli_abort_poll);
}

static void handle_line(char *line)
{
    char *argv[CLI_ARGC_MAX];
    int argc = split_args(line, argv, CLI_ARGC_MAX);
    unsigned i;

    if (argc <= 0)
    {
        return;
    }

    for (i = 0U; i < (unsigned)(sizeof cmds / sizeof cmds[0]); ++i)
    {
        if (strcmp(argv[0], cmds[i].name) == 0)
        {
            cmds[i].handler(argc, argv);
            return;
        }
    }
    uart_write_line("unknown command; type help");
}

void cli_init(void)
{
    line_len = 0U;
}

void cli_poll(void)
{
    int c = uart_getc_nb();
    if (c < 0)
    {
        return;
    }

    /* screen sends CR+LF. Treat CR as Enter and drop LF. */
    if (c == '\n')
    {
        return;
    }
    if (c == '\r')
    {
        uart_write("\r\n");
        line_buf[line_len] = '\0';
        handle_line(line_buf);
        line_len = 0U;
        uart_write("> ");
        return;
    }

    if ((c == 0x08) || (c == 0x7F))
    {
        if (line_len > 0U)
        {
            line_len--;
            uart_write("\b \b");
        }
        return;
    }

    if ((c >= 32) && (c < 127) && (line_len < (LINE_MAX - 1U)))
    {
        line_buf[line_len++] = (char)c;
        uart_putc((char)c);
    }
}
