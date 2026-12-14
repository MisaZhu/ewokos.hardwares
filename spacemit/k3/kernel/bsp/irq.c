#include <kernel/irq.h>
#include <kernel/hw_info.h>
#include <mm/mmu.h>
#include <csr.h>
#include <arch_context.h>

#include "aia.h"
#include "fdt.h"

extern void k3_uart_irq_enable(void);
extern void k3_early_puts(const char *s);
extern void k3_uart_irq_disable(void);
extern void k3_uart_irq(void);

void irq_init_arch(void) {
    if(k3_aia_init() != 0)
        printf("[K3] AIA init failed\n");
}

void irq_enable_arch(uint32_t irq) {
    if(irq == IRQ_TIMER0)
        csr_set(sie, SIE_STIE);
    else if(irq == IRQ_IPI || irq == IRQ_SOFT)
        csr_set(sie, SIE_SSIE);
    else if(irq < K3_AIA_MAX_SOURCE) {
        k3_aia_enable(irq, (uint32_t)k3_boot_hartid);
        /* 与 irq_disable_arch 对称:投递用户 handler 时关掉了 UART IER.ERBFI,
           handler 返回重新使能时必须把 UART 侧 RX 中断也打开,否则只有第一个
           字节能触发中断,后续 RX 永远静默。 */
        if(irq == K3_AIA_UART0_IRQ)
            k3_uart_irq_enable();
    }
}

void irq_disable_arch(uint32_t irq) {
    if(irq == IRQ_TIMER0)
        csr_clear(sie, SIE_STIE);
    else if(irq == IRQ_IPI || irq == IRQ_SOFT)
        csr_clear(sie, SIE_SSIE);
    else if(irq < K3_AIA_MAX_SOURCE) {
        k3_aia_disable(irq);
        if(irq == K3_AIA_UART0_IRQ)
            k3_uart_irq_disable();
    }
}

void irq_enable_core_arch(uint32_t core, uint32_t irq) {
    (void)core;
    irq_enable_arch(irq);
}

inline uint32_t irq_get_arch(void) {
    /* UART0 RX 由用户态 k3_uartd 轮询 RBR,内核只 claim,不消费字节。 */
    return k3_aia_claim();
}

inline uint32_t irq_get_unified_arch(uint32_t irqno) {
    return irqno;
}

inline void irq_eoi_arch(uint32_t irq_raw) {
    (void)irq_raw;
}
