#ifndef BOARD_H
#define BOARD_H

#include "xmc_gpio.h"
#include "xmc_common.h"

#include <stdint.h>

/* AUTO P5.0, RELEASE P5.1, CLOSE P5.2, OPEN P5.3, servo P1.14 */
#define CLAW_AUTO_PORT            XMC_GPIO_PORT5
#define CLAW_AUTO_PIN             0U
#define CLAW_RELEASE_PORT         XMC_GPIO_PORT5
#define CLAW_RELEASE_PIN          1U
#define CLAW_CLOSE_PORT           XMC_GPIO_PORT5
#define CLAW_CLOSE_PIN            2U
#define CLAW_OPEN_PORT            XMC_GPIO_PORT5
#define CLAW_OPEN_PIN             3U

#define SERVO_PORT                XMC_GPIO_PORT1
#define SERVO_PIN                 14U

#endif
