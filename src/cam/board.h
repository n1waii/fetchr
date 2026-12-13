#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"
#include "xmc_uart.h"
#include "delay.h"

#include <stdint.h>

/* Pixy SCL P5.6 SDA P5.7, BT TX P2.14 RX P2.15 */
#define PIXY_SCL_PORT             XMC_GPIO_PORT5
#define PIXY_SCL_PIN              6U
#define PIXY_SDA_PORT             XMC_GPIO_PORT5
#define PIXY_SDA_PIN              7U

#define BT_UART_CH                XMC_UART1_CH0
#define BT_UART_BAUD              38400U
#define BT_UART_RX_SOURCE         2U
#define BT_TX_PORT                XMC_GPIO_PORT2
#define BT_TX_PIN                 14U
#define BT_RX_PORT                XMC_GPIO_PORT2
#define BT_RX_PIN                 15U

#endif
