#include "fmt.h"

#include <stdio.h>
#include <stdint.h>

static void write_tenths(char *out, size_t n, int32_t tenths, int neg)
{
    if (neg != 0)
    {
        (void)snprintf(out, n, "-%ld.%ld", (long)(tenths / 10), (long)(tenths % 10));
    }
    else
    {
        (void)snprintf(out, n, "%ld.%ld", (long)(tenths / 10), (long)(tenths % 10));
    }
}

void fmt_tenth(char *out, size_t n, float value)
{
    int neg = 0;

    if (value < 0.0f)
    {
        neg = 1;
        value = -value;
    }
    write_tenths(out, n, (int32_t)((value * 10.0f) + 0.5f), neg);
}

void fmt_tenth_i(char *out, size_t n, int tenths)
{
    int neg = 0;

    if (tenths < 0)
    {
        neg = 1;
        tenths = -tenths;
    }
    write_tenths(out, n, (int32_t)tenths, neg);
}
