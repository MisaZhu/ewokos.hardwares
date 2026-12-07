/* SPDX-License-Identifier: Apache-2.0 */

#ifndef A210_UART_H
#define A210_UART_H

#include <stdbool.h>
#include <stdint.h>

#define A210_UART_DATA 0U
#define A210_UART_LSR 5U
#define A210_UART_LSR_DR (1U << 0)
#define A210_UART_LSR_THRE (1U << 5)
#define A210_UART_POLL_LIMIT 1000000U

static inline bool a210_uart_putc(volatile uint32_t *uart, uint8_t byte)
{
    for (uint32_t polls = 0; polls < A210_UART_POLL_LIMIT; ++polls) {
        if (uart[A210_UART_LSR] & A210_UART_LSR_THRE) {
            uart[A210_UART_DATA] = byte;
            return true;
        }
    }
    return false;
}

#endif
