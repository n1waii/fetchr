#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"
#include "xmc_uart.h"
#include "delay.h"

#include <stdint.h>

/* X step P1.0 dir P2.12, Y step P1.1 dir P2.11
 * Z step P1.8 dir P1.9, A step P3.7 dir P3.9, EN P1.10
 * cam RX P2.15, USB P1.5 TX P1.4 RX
 */
#define CAM_UART_CH               XMC_UART1_CH0
#define CAM_UART_BAUD             38400U
#define CAM_UART_RX_SOURCE        2U
#define CAM_UART_RX_PORT          XMC_GPIO_PORT2
#define CAM_UART_RX_PIN           15U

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

#define A_STEP_PORT               XMC_GPIO_PORT3
#define A_STEP_PIN                7U
#define A_DIR_PORT                XMC_GPIO_PORT3
#define A_DIR_PIN                 9U

#define EN_PORT                   XMC_GPIO_PORT1
#define EN_PIN                    10U
#define LED_PORT                  XMC_GPIO_PORT5
#define LED_PIN                   9U

#define JOY_VADC_GROUP            VADC_G0
#define JOY_VADC_GROUP_NUM        0U
#define JOY_VADC_CHANNEL          0U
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

#endif
