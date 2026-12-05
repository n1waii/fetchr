#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"
#include "xmc_uart.h"

#include <stdint.h>

/* CNC Shield V3 sits on the top sockets of the XMC4700 Relax.
 * X, Y, and Z step/dir come through that stack. A step and A dir
 * are jumper wires to header X2. EN is one pin for every driver.
 * Microstep jumpers are per driver, not GPIOs. MS1+MS2+MS3 shorted
 * is 1/16 on an A4988.
 *
 *   Shield        Chip pin
 *   X step        P1.0
 *   X dir         P2.12
 *   Y step        P1.1
 *   Y dir         P2.11
 *   Z step        P1.8
 *   Z dir         P1.9
 *   A step        P5.0   wire from the shield pin marked A.STEP
 *   A dir         P5.1   wire from the shield pin marked A.DIR
 *   EN (low=on)   P1.10
 */

#define UART_CH                   XMC_UART0_CH0
#define UART_BAUD                 115200U
#define UART_RX_SOURCE            1U     /* P1.4 is U0C0.DX0B, the debug USB RX */
#define UART_TX_PORT              XMC_GPIO_PORT1
#define UART_TX_PIN               5U     /* P1.5 ALT2 */
#define UART_RX_PORT              XMC_GPIO_PORT1
#define UART_RX_PIN               4U

#define X_STEP_PORT               XMC_GPIO_PORT1
#define X_STEP_PIN                0U
#define X_DIR_PORT                XMC_GPIO_PORT2
#define X_DIR_PIN                 12U

#define Y_STEP_PORT               XMC_GPIO_PORT1
#define Y_STEP_PIN                1U
#define Y_DIR_PORT                XMC_GPIO_PORT2
#define Y_DIR_PIN                 11U

#define Z_STEP_PORT               XMC_GPIO_PORT1
#define Z_STEP_PIN                8U
#define Z_DIR_PORT                XMC_GPIO_PORT1
#define Z_DIR_PIN                 9U

#define A_STEP_PORT               XMC_GPIO_PORT5
#define A_STEP_PIN                0U
#define A_DIR_PORT                XMC_GPIO_PORT5
#define A_DIR_PIN                 1U

#define EN_PORT                   XMC_GPIO_PORT1
#define EN_PIN                    10U    /* active low, all drivers */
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
