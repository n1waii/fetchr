#include "cybsp.h"
#include "cy_utils.h"

#include "uart.h"
#include "motor.h"
#include "calib.h"
#include "cli.h"
#include "motion.h"
#include "ps2.h"
#include "cam_link.h"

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
    motion_init();
    cli_init();
    ps2_init();
    cam_link_init();

    XMC_Delay(50);
    uart_write_line("");
    uart_write_line("Fetchr motors x y z a ready. USB 115200 8N1. Type help.");
    uart_write_line("Load 393 g. Each driver micro 16, MS1 MS2 MS3 shorted.");
    uart_write_line("xyz dx dy dz moves all 4 cables. +z is up.");
    cli_print_help();
    cli_print_status();
    uart_write("> ");

    for (;;)
    {
        cam_link_poll();
        cli_poll();
        ps2_poll();
    }
}
