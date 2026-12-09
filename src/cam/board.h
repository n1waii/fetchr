#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"
#include "xmc_uart.h"
#include "delay.h"

#include <stdint.h>

/* USB debug UART is src/shared/uart.c: P1.4 RX, P1.5 TX, 115200. */

/* Pixy I2C. SCL P5.6, SDA P5.7. This board is the camera, not the gantry. */
#define PIXY_SCL_PORT             XMC_GPIO_PORT5
#define PIXY_SCL_PIN              6U
#define PIXY_SDA_PORT             XMC_GPIO_PORT5
#define PIXY_SDA_PIN              7U

/* Bluetooth module UART, the sketch's Serial1. 38400 8N1.
 * Relax kit header UART: TX P2.14 (D1) U1C0.DOUT0 ALT2,
 * RX P2.15 (D0) U1C0.DX0C. Change these if the module is on other pins. */
#define BT_UART_CH                XMC_UART1_CH0
#define BT_UART_BAUD              38400U
#define BT_UART_RX_SOURCE         2U
#define BT_TX_PORT                XMC_GPIO_PORT2
#define BT_TX_PIN                 14U
#define BT_RX_PORT                XMC_GPIO_PORT2
#define BT_RX_PIN                 15U

#endif
