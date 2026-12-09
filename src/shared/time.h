#ifndef TIME_H
#define TIME_H

#include <stdint.h>

/* DWT cycle counter. Wraps about every 30 s at 144 MHz. Unsigned deltas are fine inside that. */
void time_init(void);
uint32_t time_us(void);
uint32_t time_ms(void);

#endif
