#include <dev/uart.h>
#include <kernel/hw_info.h>
#include <kprintf.h>
#include <mm/mmu.h>

#define UART0 (_sys_info.mmio.v_base)
#define UART_RBR (UART0 + (0 << 2))
#define UART_IER (UART0 + (1 << 2))
#define UART_LSR (UART0 + (5 << 2))
#define UART_THR (UART0 + (0 << 2))
#define UART_LSR_THRE 0x20
#define UART_LSR_DR 0x01

int32_t uart_dev_init(uint32_t baud) {
    (void)baud;
    return 0;
}

void k3_uart_irq_enable(void) {
    put32(UART_IER, 0x01);
}

void k3_uart_irq_disable(void) {
    put32(UART_IER, 0);
}

void k3_uart_irq(void) {
    while((get32(UART_LSR) & UART_LSR_DR) != 0) {
        uint8_t c = (uint8_t)get32(UART_RBR);
        uart_write(&c, 1);
        printf("[K3] uart rx=0x%02x\n", c);
    }
}

int32_t uart_write(const void *data, uint32_t size) {
    const uint8_t *bytes = data;
    for(uint32_t i = 0; i < size; i++) {
        while((get32(UART_LSR) & UART_LSR_THRE) == 0)
            ;
        put32(UART_THR, bytes[i]);
    }
    return (int32_t)size;
}
