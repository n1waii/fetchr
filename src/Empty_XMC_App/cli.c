#include "cli.h"
#include "board.h"
#include "uart.h"
#include "motor.h"
#include "calib.h"
#include "joystick.h"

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

static void print_move_result(uint32_t done)
{
    char buf[96];
    (void)snprintf(buf, sizeof(buf),
                   "done pulses=%lu aborted=%u load_g=%lu emitted=%lu",
                   (unsigned long)done,
                   (unsigned)motor_was_aborted(MOTOR_X),
                   (unsigned long)calib_get_load(),
                   (unsigned long)motor_emitted(MOTOR_X));
    uart_write_line(buf);
}

void cli_print_status(void)
{
    char buf[192];
    (void)snprintf(buf, sizeof(buf),
                   "en=%u dir=%u micro=%lu us_hi=%lu us_lo=%lu joy=%u emitted=%lu",
                   (unsigned)motor_is_enabled(MOTOR_X),
                   (unsigned)motor_get_dir(MOTOR_X),
                   (unsigned long)motor_get_microstep(MOTOR_X),
                   (unsigned long)motor_get_pulse_high_us(MOTOR_X),
                   (unsigned long)motor_get_pulse_low_us(MOTOR_X),
                   (unsigned)joystick_is_enabled(),
                   (unsigned long)motor_emitted(MOTOR_X));
    uart_write_line(buf);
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
static void cmd_joy(int argc, char **argv);

static const cli_cmd_t cmds[] = {
    { "help",   cmd_help,   "this text" },
    { "?",      cmd_help,   "this text" },
    { "status", cmd_status, "print settings" },
    { "en",     cmd_en,     "enable driver (holding)" },
    { "dis",    cmd_dis,    "disable driver (drops a hanging load)" },
    { "dir",    cmd_dir,    "dir 0|1" },
    { "rev",    cmd_rev,    "flip DIR" },
    { "load",   cmd_load,   "load <grams>  log-only hanging mass" },
    { "micro",  cmd_micro,  "micro <1|2|4|8|16>  jumper mode" },
    { "us",     cmd_us,     "us <microseconds>  pulse high and low" },
    { "move",   cmd_move,   "move <n>  emit n rising STEP edges" },
    { "turn",   cmd_turn,   "turn <revs>  revs * 200 * micro pulses" },
    { "scale",  cmd_scale,  "scale <mm/pulse>  save measured scale" },
    { "go",     cmd_go,     "go <mm>  move using scale" },
    { "cal",    cmd_cal,    "cal <start_mm> <end_mm>  scale from last move" },
    { "joy",    cmd_joy,    "joy on|off  live VRy jog on Abort/A0" },
};

void cli_print_help(void)
{
    unsigned i;
    uart_write_line("Fetchr X-axis CLI  (s during a move aborts, keeps holding)");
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
    uart_write_line("enabled (holding)");
}

static void cmd_dis(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    joystick_set_enabled(0U);
    motor_set_enabled(MOTOR_X, 0U);
    uart_write_line("disabled (no holding torque)");
}

static void cmd_dir(int argc, char **argv)
{
    if (argc < 2)
    {
        uart_write_line("usage: dir 0|1");
        return;
    }
    motor_set_dir(MOTOR_X, (uint8_t)(atoi(argv[1]) != 0));
    cli_print_status();
}

static void cmd_rev(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    motor_toggle_dir(MOTOR_X);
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
    if (argc < 2)
    {
        uart_write_line("usage: micro <1|2|4|8|16>");
        return;
    }
    if (motor_set_microstep(MOTOR_X, (uint32_t)atoi(argv[1])) == 0U)
    {
        uart_write_line("micro must be 1, 2, 4, 8, or 16");
        return;
    }
    cli_print_status();
}

static void cmd_us(int argc, char **argv)
{
    if (argc < 2)
    {
        uart_write_line("usage: us <microseconds>");
        return;
    }
    if (motor_set_pulse_us(MOTOR_X, (uint32_t)atoi(argv[1])) == 0U)
    {
        uart_write_line("us must be >= 5");
        return;
    }
    cli_print_status();
}

static void cmd_move(int argc, char **argv)
{
    long n;
    uint32_t done;
    if (argc < 2)
    {
        uart_write_line("usage: move <n>");
        return;
    }
    n = atol(argv[1]);
    if ((n <= 0) || ((uint32_t)n > PULSE_MAX))
    {
        uart_write_line("move 1..50000");
        return;
    }
    done = motor_move_pulses(MOTOR_X, (uint32_t)n, cli_abort_poll);
    print_move_result(done);
    uart_write_line("then: cal <start_mm> <end_mm>");
}

static void cmd_turn(int argc, char **argv)
{
    long revs;
    uint32_t done;
    if (argc < 2)
    {
        uart_write_line("usage: turn <revs>");
        return;
    }
    revs = atol(argv[1]);
    if (revs <= 0)
    {
        uart_write_line("turn <positive revs>");
        return;
    }
    done = motor_turn_revs(MOTOR_X, (uint32_t)revs, cli_abort_poll);
    if (done == 0U)
    {
        uart_write_line("too many pulses; lower revs or use move");
        return;
    }
    print_move_result(done);
}

static void cmd_scale(int argc, char **argv)
{
    if (argc < 2)
    {
        uart_write_line("usage: scale <mm/pulse>");
        return;
    }
    if (calib_set_scale(strtof(argv[1], NULL)) == 0U)
    {
        uart_write_line("scale must be > 0");
        return;
    }
    cli_print_status();
}

static void cmd_go(int argc, char **argv)
{
    float mm;
    uint32_t done;
    if (argc < 2)
    {
        uart_write_line("usage: go <mm>");
        return;
    }
    if (calib_get_mm_per_pulse() <= 0.0f)
    {
        uart_write_line("set scale or run cal first");
        return;
    }
    mm = strtof(argv[1], NULL);
    if (mm <= 0.0f)
    {
        uart_write_line("go <positive mm>");
        return;
    }
    done = motor_move_mm(MOTOR_X, mm, cli_abort_poll);
    if (done == 0U)
    {
        uart_write_line("go produced an out-of-range pulse count");
        return;
    }
    print_move_result(done);
}

static void cmd_cal(int argc, char **argv)
{
    float start_mm;
    float end_mm;
    char buf[96];
    if (argc < 3)
    {
        uart_write_line("usage: cal <start_mm> <end_mm>");
        return;
    }
    if (calib_last_pulses() == 0U)
    {
        uart_write_line("run move or turn first");
        return;
    }
    start_mm = strtof(argv[1], NULL);
    end_mm = strtof(argv[2], NULL);
    if (calib_from_travel(start_mm, end_mm) == 0U)
    {
        uart_write_line("travel must be > 0");
        return;
    }
    (void)snprintf(buf, sizeof(buf),
                   "scale from |%.3f-%.3f| / %lu pulses",
                   (double)start_mm,
                   (double)end_mm,
                   (unsigned long)calib_last_pulses());
    uart_write_line(buf);
    cli_print_status();
}

static void cmd_joy(int argc, char **argv)
{
    if ((argc < 2) ||
        ((strcmp(argv[1], "on") != 0) && (strcmp(argv[1], "off") != 0)))
    {
        uart_write_line("usage: joy on|off");
        return;
    }
    joystick_set_enabled((strcmp(argv[1], "on") == 0) ? 1U : 0U);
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
        /* A bare CR is what the USB serial port echoes for every line we
         * print. Reprinting the prompt on those turns into a flood, so only
         * a CR after real characters runs a command. */
        if (line_len == 0U)
        {
            return;
        }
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
