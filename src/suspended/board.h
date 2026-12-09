#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"

#include <stdint.h>

/* USB debug UART is src/shared/uart.c: P1.4 RX, P1.5 TX, 115200. */

/* ESP32 #2 drives these as levels. Pull-down. No camera on this board. */
#define CLAW_AUTO_PORT            XMC_GPIO_PORT5
#define CLAW_AUTO_PIN             0U
#define CLAW_RELEASE_PORT         XMC_GPIO_PORT5
#define CLAW_RELEASE_PIN          1U
#define CLAW_CLOSE_PORT           XMC_GPIO_PORT5
#define CLAW_CLOSE_PIN            2U
#define CLAW_OPEN_PORT            XMC_GPIO_PORT5
#define CLAW_OPEN_PIN             3U

/* Bus servo, bit-banged 115200. Idle high. P1.14. */
#define SERVO_PORT                XMC_GPIO_PORT1
#define SERVO_PIN                 14U

#endif
