#include "uart.h"
#include "board.h"

#include "xmc_usic.h"

/* The debug USB port copies transmitted bytes back into RX. Remember the
 * last few so those copies are dropped and a prompt cannot type itself. */
#define TX_ECHO_KEEP 4U

static uint8_t tx_echo[TX_ECHO_KEEP];
static uint8_t tx_echo_len;

static void tx_echo_push(uint8_t c)
{
    if (tx_echo_len == TX_ECHO_KEEP)
    {
        uint8_t i;
        for (i = 1U; i < TX_ECHO_KEEP; ++i)
        {
            tx_echo[i - 1U] = tx_echo[i];
        }
        tx_echo_len = TX_ECHO_KEEP - 1U;
    }
    tx_echo[tx_echo_len++] = c;
}

static uint8_t tx_echo_take(uint8_t c)
{
    uint8_t i;
    uint8_t j;

    for (i = 0U; i < tx_echo_len; ++i)
    {
        if (tx_echo[i] != c)
        {
            continue;
        }
        for (j = i + 1U; j < tx_echo_len; ++j)
        {
            tx_echo[j - 1U] = tx_echo[j];
        }
        tx_echo_len--;
        return 1U;
    }
    return 0U;
}

void uart_putc(char c)
{
    XMC_UART_CH_Transmit(UART_CH, (uint16_t)(uint8_t)c);
    tx_echo_push((uint8_t)c);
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

    {
        uint8_t c = (uint8_t)(XMC_UART_CH_GetReceivedData(UART_CH) & 0xFFU);
        if (tx_echo_take(c) != 0U)
        {
            return -1;
        }
        return (int)c;
    }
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
