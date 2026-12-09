#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include "xmc_gpio.h"

#include <stdint.h>

/* Bit-banged I2C. SCL and SDA are on the same port.
 * Half period is 10 us. Drive low is push-pull. Release is input pull-up. */
typedef struct {
    XMC_GPIO_PORT_t *port;
    uint8_t scl;
    uint8_t sda;
} soft_i2c_t;

void soft_i2c_init(const soft_i2c_t *bus);
uint8_t soft_i2c_probe(const soft_i2c_t *bus, uint8_t addr7);

/* Write reg, repeated start, read n bytes. 1 = the device acked. */
uint8_t soft_i2c_read_block(const soft_i2c_t *bus, uint8_t addr7,
                            uint8_t reg, uint8_t *out, uint8_t n);

#endif
