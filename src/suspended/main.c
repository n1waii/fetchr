#include "cybsp.h"
#include "cy_utils.h"

#include "uart.h"
#include "claw.h"

#include "xmc_common.h"

int main(void)
{
    cy_rslt_t result = cybsp_init();

    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    uart_init();
    XMC_Delay(500U);
    claw_init();

    for (;;)
    {
        claw_poll();
    }
}
