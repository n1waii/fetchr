#include "time.h"

#include "xmc_scu.h"
#include "xmc_common.h"

static uint32_t cyc_per_us = 144U;

void time_init(void)
{
    uint32_t hz = XMC_SCU_CLOCK_GetCpuClockFrequency();

    if (hz < 1000000U)
    {
        hz = 144000000U;
    }
    cyc_per_us = hz / 1000000U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

uint32_t time_us(void)
{
    return DWT->CYCCNT / cyc_per_us;
}

uint32_t time_ms(void)
{
    return DWT->CYCCNT / (cyc_per_us * 1000U);
}
