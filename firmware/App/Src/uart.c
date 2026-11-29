#include "uart.h"
#include "config.h"
#include "main.h"

// USART2 receive: the ISR puts bytes into a ring buffer, the main loop takes them out.
// Sending goes through printf -> retarget.c.

_Static_assert((UART_RX_BUF_SIZE & (UART_RX_BUF_SIZE - 1U)) == 0U,
               "UART_RX_BUF_SIZE must be a power of two");

#define RX_MASK (UART_RX_BUF_SIZE - 1U)

static volatile uint8_t rx_buf[UART_RX_BUF_SIZE];
static volatile uint32_t rx_head; // next byte to write, written only by ISR
static volatile uint32_t rx_tail; // next byte to read, written only by main loop
static volatile uint32_t rx_drop_count; // lost/corrupted bytes since init, written only by ISR
static uint32_t rx_drop_seen; // rx_drop_count at the last report, written only by main loop

mod_status_t uart_init(void)
{
    if ((USART2->CR1 & USART_CR1_UE) == 0U) // USART2 not initialized by CubeMX
    {
        return MOD_FAIL;
    }

    rx_head = 0U;
    rx_tail = 0U;
    rx_drop_count = 0U;
    rx_drop_seen = 0U;

    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF; // clear errors left from startup
    USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE; // must be last: from here ISR can run

    return MOD_OK;
}

void USART2_IRQHandler(void) // overrides weak symbol from startup file, name must match exactly
{
    uint32_t isr = USART2->ISR;

    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U)
    {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF; // ORE does not clear itself -> interrupt storm
        (void)USART2->RDR; // read to clear the error, even if the byte is not valid
        rx_drop_count++;
        return; // drop the byte, do not put it in the buffer if is not valid
    }

    if ((isr & USART_ISR_RXNE_RXFNE) != 0U)
    {
        uint8_t byte = (uint8_t)USART2->RDR; // clears RXNE, read always, even if buffer is full
        uint32_t next = (rx_head + 1U) & RX_MASK;

        if (next == rx_tail) // buffer full, drop new byte
        {
            rx_drop_count++;
        }
        else
        {
            rx_buf[rx_head] = byte; // data first, then index
            rx_head = next;
        }
    }
}

bool uart_read_byte(uint8_t *out)
{
    uint32_t tail = rx_tail;

    if (tail == rx_head)
    {
        return false;
    }

    *out = rx_buf[tail]; // read first, then free the slot
    rx_tail = (tail + 1U) & RX_MASK;
    return true;
}

bool uart_take_overflow(void) // counter instead of flag: one writer per variable, no lost events
{
    uint32_t count = rx_drop_count; // read once

    if (count == rx_drop_seen)
    {
        return false;
    }

    rx_drop_seen = count;
    return true;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 * FIFO is off (CubeMX), so read the "[alternate]" versions of CR1 and ISR.
 *
 * USART2->CR1   40.8.2   p. 1743   UE = USART on; RXNEIE = interrupt when a byte arrives
 * USART2->ISR   40.8.10  p. 1764   flags: RXNE = byte waiting; ORE/FE/NE/PE = errors
 * USART2->ICR   40.8.11  p. 1769   write 1 to clear an error flag
 * USART2->RDR   40.8.12  p. 1771   received byte; reading it clears RXNE
 *
 * Chapter 40 USART/UART, p. 1689.
 * --------------------------------------------------------------------------------------------- */
