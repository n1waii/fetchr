#include "cli.h"
#include "board.h"
#include "uart.h"
#include "motor.h"
#include "calib.h"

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

static uint8_t cli_abort_poll(void)
{
    int c = uart_getc_nb();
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
                       "%s dir=%u micro=%lu us=%lu emitted=%lu",
                       motor_name(id),
                       (unsigned)motor_get_dir(id),
                       (unsigned long)motor_get_microstep(id),
                       (unsigned long)motor_get_pulse_high_us(id),
                       (unsigned long)motor_emitted(id));
        uart_write_line(buf);
    }
    calib_print();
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

static const cli_cmd_t cmds[] = {
    { "help",   cmd_help,   "this text" },
    { "?",      cmd_help,   "this text" },
    { "status", cmd_status, "print settings" },
    { "en",     cmd_en,     "enable all drivers (holding)" },
    { "dis",    cmd_dis,    "disable all (drops a hanging load)" },
    { "dir",    cmd_dir,    "dir <x|y|z|a> 0|1" },
    { "rev",    cmd_rev,    "rev <x|y|z|a>" },
    { "load",   cmd_load,   "load <grams>  log-only hanging mass" },
    { "micro",  cmd_micro,  "micro <x|y|z|a> <1|2|4|8|16>" },
    { "us",     cmd_us,     "us <x|y|z|a> <microseconds>" },
    { "move",   cmd_move,   "move <x|y|z|a> <n>" },
    { "turn",   cmd_turn,   "turn <x|y|z|a> <revs>" },
    { "scale",  cmd_scale,  "scale <x|y|z|a> <mm/pulse>" },
    { "go",     cmd_go,     "go <x|y|z|a> <mm>" },
    { "cal",    cmd_cal,    "cal <x|y|z|a> <start_mm> <end_mm>" },
};

void cli_print_help(void)
{
    unsigned i;
    uart_write_line("Fetchr motors x y z a  (s during a move aborts, keeps holding)");
    for (i = 0U; i < (unsigned)(sizeof cmds / sizeof cmds[0]); ++i)
    {
        char buf[96];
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
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: micro <x|y|z|a> <1|2|4|8|16>");
        return;
    }
    if (motor_set_microstep(id, (uint32_t)atoi(argv[2])) == 0U)
    {
        uart_write_line("micro must be 1, 2, 4, 8, or 16");
        return;
    }
    cli_print_status();
}

static void cmd_us(int argc, char **argv)
{
    motor_id_t id;
    if ((argc < 3) || (parse_motor(argv[1], &id) == 0U))
    {
        uart_write_line("usage: us <x|y|z|a> <microseconds>");
        return;
    }
    if (motor_set_pulse_us(id, (uint32_t)atoi(argv[2])) == 0U)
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
