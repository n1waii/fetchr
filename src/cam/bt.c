#include "bt.h"
#include "board.h"
#include "uart.h"

static const uart_link_t bt = {
    .channel = BT_UART_CH,
    .baud = BT_UART_BAUD,
    .rx_source = BT_UART_RX_SOURCE,
    .tx_port = BT_TX_PORT,
    .tx_pin = BT_TX_PIN,
    .rx_port = BT_RX_PORT,
    .rx_pin = BT_RX_PIN,
    .rx_fifo = XMC_USIC_CH_FIFO_DISABLED
};

void bt_init(void)
{
    uart_link_init(&bt);
}

void bt_write(const char *s)
{
    uart_link_write(&bt, s);
}
