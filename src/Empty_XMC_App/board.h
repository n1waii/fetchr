#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"
#include "xmc_uart.h"

#include <stdint.h>

/* CNC Shield V3 stacked on XMC4700 Relax Lite. X axis only. */

#define UART_CH                   XMC_UART0_CH0
#define UART_BAUD                 115200U
#define UART_RX_SOURCE            1U     /* P1.4 is U0C0.DX0B, the debug USB RX */
#define UART_TX_PORT              XMC_GPIO_PORT1
#define UART_TX_PIN               5U     /* P1.5 ALT2 */
#define UART_RX_PORT              XMC_GPIO_PORT1
#define UART_RX_PIN               4U

#define STEP_PORT                 XMC_GPIO_PORT1
#define STEP_PIN                  0U     /* D2 */
#define DIR_PORT                  XMC_GPIO_PORT2
#define DIR_PIN                   12U    /* D5 */
#define EN_PORT                   XMC_GPIO_PORT1
#define EN_PIN                    10U    /* D8, active low */
#define LED_PORT                  XMC_GPIO_PORT5
#define LED_PIN                   9U     /* active low */

#define JOY_VADC_GROUP            VADC_G0
#define JOY_VADC_GROUP_NUM        0U
#define JOY_VADC_CHANNEL          0U     /* P14.0 / Abort / A0 */
#define JOY_VADC_RESULT_REG       0U

#define ENABLE_SETTLE_MS          1U
#define DIR_SETUP_US              200U
#define LINE_MAX                  80U
#define PULSE_MAX                 50000U
#define PULSE_US_MIN              5U
#define CLI_ARGC_MAX              8U

#define JOY_ADC_MAX               4095U
#define JOY_DEADZONE              250
#define JOY_INVERT_DIR            0
#define JOY_MAX_FULL_STEPS_PER_SEC 400U
#define JOY_MIN_FULL_STEPS_PER_SEC  40U
#define JOY_STEP_HIGH_US          5U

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
