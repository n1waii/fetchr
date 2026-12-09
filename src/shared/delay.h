#ifndef DELAY_H
#define DELAY_H

#include "xmc_common.h"

#include <stdint.h>

static inline void board_delay_us(uint32_t us)
{
    while (us > 60000U)
    {
        XMC_DelayUs(60000U);
        us -= 60000U;
    }
    if (us > 0U)
    {
        XMC_DelayUs((uint16_t)us);
    }
}

#endif
