#include "uart.h"

/* Relax kit USB UART. Same pins on ground, cam, and suspended. */
static const uart_link_t usb = {
    .channel = XMC_UART0_CH0,
    .baud = 115200U,
    .rx_source = 1U,              /* P1.4 is U0C0.DX0B */
    .tx_port = XMC_GPIO_PORT1,
    .tx_pin = 5U,                 /* P1.5 ALT2 */
    .rx_port = XMC_GPIO_PORT1,
    .rx_pin = 4U,
    .rx_fifo = XMC_USIC_CH_FIFO_DISABLED
};

void uart_link_init(const uart_link_t *link)
{
    const XMC_UART_CH_CONFIG_t uart_cfg = {
        .baudrate = link->baud,
        .data_bits = 8U,
        .frame_length = 8U,
        .stop_bits = 1U,
        .oversampling = 16U,
        .parity_mode = XMC_USIC_CH_PARITY_MODE_NONE
    };
    const XMC_GPIO_CONFIG_t tx_cfg = {
        .mode = XMC_GPIO_MODE_OUTPUT_PUSH_PULL_ALT2,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SOFT_EDGE
    };
    const XMC_GPIO_CONFIG_t rx_cfg = {
        .mode = XMC_GPIO_MODE_INPUT_TRISTATE,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SOFT_EDGE
    };

    XMC_UART_CH_Init(link->channel, &uart_cfg);
    if (link->rx_port != 0)
    {
        XMC_UART_CH_SetInputSource(link->channel, XMC_UART_CH_INPUT_RXD, link->rx_source);
        if (link->rx_fifo != XMC_USIC_CH_FIFO_DISABLED)
        {
            XMC_USIC_CH_RXFIFO_Configure(link->channel, 0U, link->rx_fifo, 0U);
        }
    }
    XMC_UART_CH_Start(link->channel);
    if ((link->rx_port != 0) && (link->rx_fifo != XMC_USIC_CH_FIFO_DISABLED))
    {
        XMC_USIC_CH_RXFIFO_Flush(link->channel);
    }
    if (link->tx_port != 0)
    {
        XMC_GPIO_Init(link->tx_port, link->tx_pin, &tx_cfg);
    }
    if (link->rx_port != 0)
    {
        XMC_GPIO_Init(link->rx_port, link->rx_pin, &rx_cfg);
    }
}

void uart_link_putc(const uart_link_t *link, char c)
{
    XMC_UART_CH_Transmit(link->channel, (uint16_t)(uint8_t)c);
}

void uart_link_write(const uart_link_t *link, const char *s)
{
    while (*s != '\0')
    {
        uart_link_putc(link, *s++);
    }
}

int uart_link_getc(const uart_link_t *link)
{
    if (link->rx_fifo != XMC_USIC_CH_FIFO_DISABLED)
    {
        if (XMC_USIC_CH_RXFIFO_IsEmpty(link->channel))
        {
            return -1;
        }
        return (int)(XMC_USIC_CH_RXFIFO_GetData(link->channel) & 0xFFU);
    }

    /* RDV is set only while an unread byte sits in RBUF. PSR.RIF can stay
     * set and would otherwise replay the last byte, which looks like a
     * stream of Enters. */
    if ((XMC_USIC_CH_GetReceiveBufferStatus(link->channel) &
         (XMC_USIC_CH_RBUF_STATUS_DATA_VALID0 | XMC_USIC_CH_RBUF_STATUS_DATA_VALID1)) == 0U)
    {
        return -1;
    }
    return (int)(XMC_UART_CH_GetReceivedData(link->channel) & 0xFFU);
}

void uart_init(void)
{
    uart_link_init(&usb);
}

void uart_putc(char c)
{
    uart_link_putc(&usb, c);
}

void uart_write(const char *s)
{
    uart_link_write(&usb, s);
}

void uart_write_line(const char *s)
{
    uart_write(s);
    uart_write("\r\n");
}

int uart_getc_nb(void)
{
    return uart_link_getc(&usb);
}
