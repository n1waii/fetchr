#include "uart.h"
#include "board.h"

#include "xmc_usic.h"

void uart_putc(char c)
{
    XMC_UART_CH_Transmit(UART_CH, (uint16_t)(uint8_t)c);
}

void uart_write(const char *s)
{
    while (*s != '\0')
    {
        uart_putc(*s++);
    }
}

void uart_write_line(const char *s)
{
    uart_write(s);
    uart_write("\r\n");
}

int uart_getc_nb(void)
{
    /* RDV is set only while an unread byte sits in RBUF. PSR.RIF can stay
     * set and would otherwise replay the last byte, which looks like a
     * stream of Enters. */
    if ((XMC_USIC_CH_GetReceiveBufferStatus(UART_CH) &
         (XMC_USIC_CH_RBUF_STATUS_DATA_VALID0 | XMC_USIC_CH_RBUF_STATUS_DATA_VALID1)) == 0U)
    {
        return -1;
    }

    return (int)(XMC_UART_CH_GetReceivedData(UART_CH) & 0xFFU);
}

void uart_init(void)
{
    const XMC_UART_CH_CONFIG_t uart_cfg = {
        .baudrate = UART_BAUD,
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

    XMC_UART_CH_Init(UART_CH, &uart_cfg);
    XMC_UART_CH_SetInputSource(UART_CH, XMC_UART_CH_INPUT_RXD, UART_RX_SOURCE);
    XMC_UART_CH_Start(UART_CH);
    XMC_GPIO_Init(UART_TX_PORT, UART_TX_PIN, &tx_cfg);
    XMC_GPIO_Init(UART_RX_PORT, UART_RX_PIN, &rx_cfg);
}
