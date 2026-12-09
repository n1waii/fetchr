#ifndef UART_H
#define UART_H

#include "xmc_gpio.h"
#include "xmc_usic.h"
#include "xmc_uart.h"

#include <stdint.h>

/* One USIC UART. tx_port NULL leaves TX unwired. rx_port NULL leaves RX unwired.
 * rx_fifo XMC_USIC_CH_FIFO_DISABLED keeps the 2-byte buffer. */
typedef struct {
    XMC_USIC_CH_t *channel;
    uint32_t baud;
    uint8_t rx_source;
    XMC_GPIO_PORT_t *tx_port;
    uint8_t tx_pin;
    XMC_GPIO_PORT_t *rx_port;
    uint8_t rx_pin;
    XMC_USIC_CH_FIFO_SIZE_t rx_fifo;
} uart_link_t;

void uart_link_init(const uart_link_t *link);
void uart_link_putc(const uart_link_t *link, char c);
void uart_link_write(const uart_link_t *link, const char *s);
int uart_link_getc(const uart_link_t *link);

/* USB debug on every Relax kit. P1.5 TX, P1.4 RX, 115200 8N1. */
void uart_init(void);
void uart_putc(char c);
void uart_write(const char *s);
void uart_write_line(const char *s);
int uart_getc_nb(void);

#endif
