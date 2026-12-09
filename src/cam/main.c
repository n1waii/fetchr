#include "cybsp.h"
#include "cy_utils.h"

#include "uart.h"
#include "fmt.h"
#include "pixy.h"
#include "bt.h"

#include "xmc_common.h"

#include <stdio.h>

#define PUBLISH_MS 100U

static void print_blob(const char *name, uint8_t ok, const pixy_blob_t *blob)
{
    char num[16];

    uart_write(name);
    if (ok == 0U)
    {
        uart_write(" pixy error");
        return;
    }
    if (blob->seen == 0U)
    {
        uart_write(" none");
        return;
    }
    (void)snprintf(num, sizeof(num), " px=(%u,%u)", (unsigned)blob->x, (unsigned)blob->y);
    uart_write(num);
    if (pixy_calibrated() != 0U)
    {
        float x_in;
        float y_in;

        pixy_pixel_to_floor((float)blob->x, (float)blob->y, &x_in, &y_in);
        fmt_tenth(num, sizeof(num), x_in);
        uart_write(" x=");
        uart_write(num);
        uart_write("in y=");
        fmt_tenth(num, sizeof(num), y_in);
        uart_write(num);
        uart_write("in (");
        fmt_tenth(num, sizeof(num), x_in * 2.54f);
        uart_write(num);
        uart_write("cm, ");
        fmt_tenth(num, sizeof(num), y_in * 2.54f);
        uart_write(num);
        uart_write("cm)");
    }
    else
    {
        uart_write(" (not calibrated)");
    }
}

static int trunc_tenth(float v)
{
    return (int)(v * 10.0f);
}

static void publish(void)
{
    char line[320];
    size_t used = 0U;
    uint8_t sig;
    uint8_t any_ok = 0U;
    pixy_blob_t blobs[PIXY_SIG_COUNT];
    uint8_t ok[PIXY_SIG_COUNT];
    static uint32_t fail_count;

    line[0] = '$';
    line[1] = '\0';
    used = 1U;
    for (sig = 1U; sig <= PIXY_SIG_COUNT; ++sig)
    {
        int seen = 0;
        int x10 = 0;
        int y10 = 0;
        int wrote;

        ok[sig - 1U] = pixy_read(sig, &blobs[sig - 1U]);
        if (ok[sig - 1U] != 0U)
        {
            any_ok = 1U;
        }
        if ((ok[sig - 1U] != 0U) && (blobs[sig - 1U].seen != 0U))
        {
            seen = 1;
            if (pixy_calibrated() != 0U)
            {
                float x_in;
                float y_in;

                pixy_pixel_to_floor((float)blobs[sig - 1U].x,
                                    (float)blobs[sig - 1U].y,
                                    &x_in, &y_in);
                x10 = trunc_tenth(x_in);
                y10 = trunc_tenth(y_in);
            }
        }
        wrote = snprintf(line + used, sizeof(line) - used,
                         "%u,%d,%u,%u,%d,%d%s",
                         (unsigned)sig,
                         seen,
                         (seen != 0) ? (unsigned)blobs[sig - 1U].x : 0U,
                         (seen != 0) ? (unsigned)blobs[sig - 1U].y : 0U,
                         x10,
                         y10,
                         (sig < PIXY_SIG_COUNT) ? "," : "");
        if ((wrote < 0) || ((size_t)wrote >= (sizeof(line) - used)))
        {
            return;
        }
        used += (size_t)wrote;
    }

    if (any_ok == 0U)
    {
        fail_count++;
        if ((fail_count % 10U) == 1U)
        {
            uart_write_line("Pixy not answering. Check SCL->P5.6, SDA->P5.7, GND, and that the Pixy is powered.");
        }
    }
    else
    {
        fail_count = 0U;
    }

    bt_write(line);
    bt_write("\n");
    print_blob("sig1", ok[0], &blobs[0]);
    uart_write("  |  ");
    print_blob("sig2", ok[1], &blobs[1]);
    for (sig = 3U; sig <= PIXY_SIG_COUNT; ++sig)
    {
        if ((ok[sig - 1U] != 0U) && (blobs[sig - 1U].seen != 0U))
        {
            char extra[24];

            (void)snprintf(extra, sizeof(extra), "  |  sig%u px=(%u,%u)",
                           (unsigned)sig,
                           (unsigned)blobs[sig - 1U].x,
                           (unsigned)blobs[sig - 1U].y);
            uart_write(extra);
        }
    }
    uart_write_line("");
}

int main(void)
{
    cy_rslt_t result = cybsp_init();
    uint32_t last = 0U;

    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    uart_init();
    bt_init();
    XMC_Delay(500);
    pixy_init();
    uart_write_line("Fetchr cam. Pixy sig 1..7. Bluetooth UART 38400.");
    last = pixy_ms();

    for (;;)
    {
        int c = uart_getc_nb();

        if ((c == 'c') || (c == 'C'))
        {
            pixy_calibrate();
        }
        if ((pixy_ms() - last) >= PUBLISH_MS)
        {
            last = pixy_ms();
            publish();
        }
    }
}
