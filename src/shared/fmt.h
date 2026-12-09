#ifndef FMT_H
#define FMT_H

#include <stddef.h>

/* One decimal place, rounded. "12.3" or "-0.4". */
void fmt_tenth(char *out, size_t n, float value);

/* value is already in tenths. 123 prints "12.3". */
void fmt_tenth_i(char *out, size_t n, int tenths);

#endif
