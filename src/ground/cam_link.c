#include "cam_link.h"
#include "board.h"
#include "uart.h"
#include "fmt.h"

#include "xmc_scu.h"

#include <stdio.h>

static cam_blob_t blobs[CAM_SIG_COUNT];
static uint8_t valid;
static uint32_t line_count;
static uint32_t cpu_hz;
static uint32_t ms_now;
static uint32_t ms_stamp;
static uint32_t cyc_prev;
static uint32_t cyc_frac;
static char line[192];
static uint32_t line_len;

static void dwt_on(void)
{
    cpu_hz = XMC_SCU_CLOCK_GetCpuClockFrequency();
    if (cpu_hz < 1000000U)
    {
        cpu_hz = 144000000U;
    }
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    cyc_prev = DWT->CYCCNT;
}

/* Sample often enough that a 29 s CYCCNT wrap cannot make a dead link look new. */
static void time_tick(void)
{
    uint32_t cyc = DWT->CYCCNT;
    uint32_t dt = cyc - cyc_prev;
    uint32_t per = cpu_hz / 1000U;

    cyc_prev = cyc;
    cyc_frac += dt;
    ms_now += cyc_frac / per;
    cyc_frac %= per;
}

static int take_int(const char **p, int *out)
{
    const char *s = *p;
    int sign = 1;
    int value = 0;
    int any = 0;

    if (*s == ',')
    {
        s++;
    }
    if (*s == '-')
    {
        sign = -1;
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        value = (value * 10) + (int)(*s - '0');
        s++;
        any = 1;
    }
    if (any == 0)
    {
        return 0;
    }
    *out = sign * value;
    *p = s;
    return 1;
}

static uint8_t parse_line(const char *s)
{
    cam_blob_t next[CAM_SIG_COUNT];
    unsigned i;

    if (*s != '$')
    {
        return 0U;
    }
    s++;
    for (i = 0U; i < CAM_SIG_COUNT; ++i)
    {
        int sig;
        int seen;
        int x;
        int y;
        int x10;
        int y10;

        if (take_int(&s, &sig) == 0)
        {
            return 0U;
        }
        if (take_int(&s, &seen) == 0)
        {
            return 0U;
        }
        if (take_int(&s, &x) == 0)
        {
            return 0U;
        }
        if (take_int(&s, &y) == 0)
        {
            return 0U;
        }
        if (take_int(&s, &x10) == 0)
        {
            return 0U;
        }
        if (take_int(&s, &y10) == 0)
        {
            return 0U;
        }
        if ((sig != (int)(i + 1U)) || ((seen != 0) && (seen != 1)))
        {
            return 0U;
        }
        if ((x < 0) || (x > 255) || (y < 0) || (y > 255))
        {
            return 0U;
        }
        if ((x10 < -32768) || (x10 > 32767) || (y10 < -32768) || (y10 > 32767))
        {
            return 0U;
        }
        next[i].seen = (uint8_t)seen;
        next[i].x = (uint8_t)x;
        next[i].y = (uint8_t)y;
        next[i].x10 = (int16_t)x10;
        next[i].y10 = (int16_t)y10;
    }
    if (*s != '\0')
    {
        return 0U;
    }
    for (i = 0U; i < CAM_SIG_COUNT; ++i)
    {
        blobs[i] = next[i];
    }
    valid = 1U;
    ms_stamp = ms_now;
    line_count++;
    return 1U;
}

static void accept_byte(char c)
{
    if (c == '\r')
    {
        return;
    }
    if (c == '$')
    {
        line_len = 0U;
        line[line_len++] = '$';
        return;
    }
    if (line_len == 0U)
    {
        return;
    }
    if (c == '\n')
    {
        line[line_len] = '\0';
        (void)parse_line(line);
        line_len = 0U;
        return;
    }
    if (line_len < (sizeof(line) - 1U))
    {
        line[line_len++] = c;
    }
    else
    {
        line_len = 0U;
    }
}

static const uart_link_t cam_uart = {
    .channel = CAM_UART_CH,
    .baud = CAM_UART_BAUD,
    .rx_source = CAM_UART_RX_SOURCE,
    .tx_port = 0,
    .rx_port = CAM_UART_RX_PORT,
    .rx_pin = CAM_UART_RX_PIN,
    /* 32 bytes covers a slow step. The move loop also drains about every 1 ms. */
    .rx_fifo = XMC_USIC_CH_FIFO_SIZE_32WORDS
};

void cam_link_init(void)
{
    dwt_on();
    uart_link_init(&cam_uart);
}

void cam_link_poll(void)
{
    int c;

    time_tick();
    while ((c = uart_link_getc(&cam_uart)) >= 0)
    {
        accept_byte((char)c);
    }
}

uint8_t cam_link_valid(void)
{
    return valid;
}

uint32_t cam_link_age_ms(void)
{
    time_tick();
    if (valid == 0U)
    {
        return 0xFFFFFFFFU;
    }
    return ms_now - ms_stamp;
}

uint32_t cam_link_lines(void)
{
    return line_count;
}

const cam_blob_t *cam_link_blob(uint8_t sig)
{
    if ((sig < 1U) || (sig > CAM_SIG_COUNT))
    {
        return 0;
    }
    return &blobs[sig - 1U];
}

void cam_link_print(void)
{
    char buf[96];
    char xin[16];
    char yin[16];
    unsigned i;

    if (valid == 0U)
    {
        uart_write_line("no cam line yet");
        return;
    }
    (void)snprintf(buf, sizeof(buf), "cam age=%lums", (unsigned long)cam_link_age_ms());
    uart_write_line(buf);
    for (i = 0U; i < CAM_SIG_COUNT; ++i)
    {
        if (blobs[i].seen == 0U)
        {
            (void)snprintf(buf, sizeof(buf), "sig%u none", i + 1U);
        }
        else
        {
            fmt_tenth_i(xin, sizeof(xin), blobs[i].x10);
            fmt_tenth_i(yin, sizeof(yin), blobs[i].y10);
            (void)snprintf(buf, sizeof(buf),
                           "sig%u px=(%u,%u) x=%sin y=%sin",
                           i + 1U,
                           (unsigned)blobs[i].x,
                           (unsigned)blobs[i].y,
                           xin,
                           yin);
        }
        uart_write_line(buf);
    }
}
