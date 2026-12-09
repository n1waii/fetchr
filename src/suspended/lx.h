#ifndef LX_H
#define LX_H

#include <stdint.h>

/* Bus servo on P1.14. 0 is open, 100 is closed. */
void lx_init(void);
void lx_set(float percent, uint16_t time_ms);
void lx_remember(float percent);
float lx_percent(void);
float lx_last_sent(void);

#endif
