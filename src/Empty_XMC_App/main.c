#include "cybsp.h"
#include "cy_utils.h"

#include "uart.h"
#include "motor.h"
#include "calib.h"
#include "cli.h"
#include "joystick.h"

#include "xmc_common.h"

int main(void)
{
    cy_rslt_t result = cybsp_init();
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    uart_init();
    motor_init();
    calib_init();
    joystick_init();
    cli_init();

    XMC_Delay(50);
    uart_write_line("");
    uart_write_line("Fetchr X-axis ready. USB 115200 8N1. Type help.");
    uart_write_line("Joystick is off until 'joy on'. VRy -> Abort/A0, VCC -> 3.3 V.");
    cli_print_help();
    cli_print_status();
    uart_write("> ");

    for (;;)
    {
        cli_poll();
        joystick_poll();
    }
}
