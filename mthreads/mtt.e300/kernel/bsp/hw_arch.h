#ifndef MTT_E300_HW_ARCH_H
#define MTT_E300_HW_ARCH_H

#include <stdint.h>
#include <mm/mmu.h>
#include "mtt_e300_platform.h"
#include "fdt.h"

/*
 * MThreads MTT E300 / M1000 hardware map for the kernel BSP.
 *
 * Boot chain: M1000 boot ROM -> firmware (TF-A/OP-TEE) -> U-Boot 2025.04 ->
 * TFTP `booti` at kerneladdr 0x810200000 with dtbaddr 0x810100000.  The CPU
 * enters with x0 = physical DTB address.
 */

/* Early identity window covering U-Boot's dtbaddr and kerneladdr. */
#define MTT_E300_EARLY_WIN_BASE   0x810000000ULL
#define MTT_E300_EARLY_WIN_SIZE   (64ULL * MB)
#define MTT_E300_EARLY_WIN_VOFF   (MTT_E300_EARLY_WIN_BASE - MTT_E300_RAM_BASE)

/* All early MMIO (UART7, GICv3, CRG, PWM) sits inside the low 64MB window;
 * virtual offsets equal physical addresses relative to MTT_E300_MMIO_PHYS. */
#define MTT_E300_GICD_OFF         MTT_E300_GICD_PHYS
#define MTT_E300_GICR_OFF         MTT_E300_GICR_PHYS
#define MTT_E300_UART7_OFF        MTT_E300_UART7_PHYS

#define MTT_E300_GIC_TIMER_IRQ    27   /* virtual timer PPI 11 -> INTID 27 */
#define MTT_E300_GIC_IPI_IRQ      0    /* SGI0 */

/* Low-level debug console (bsp/dbg.c, ns16550 on uart7). */
extern int mtt_e300_serial_on;
extern void mtt_e300_dbg_putc(char c);
extern void mtt_e300_dbg_puts(const char* s);
extern void mtt_e300_dbg_write(const char* s, uint32_t size);
extern void mtt_e300_dbg_hex(uint64_t v);
extern void mtt_e300_dbg_dec(uint64_t v);

/* GICv3 (bsp/gic_v3.c) */
extern void gic_v3_init(void);
extern void gic_v3_core_init(uint32_t core);
extern void gic_v3_irq_enable(int core, int irq);
extern void gic_v3_irq_disable(int core, int irq);
extern uint32_t gic_v3_get_irq(void);
extern void gic_v3_eoi(uint32_t irq);
extern void gic_v3_send_sgi(int core, int irq);

/* Timer helpers (bsp/timer.c) */
extern void timer_enable_el0_cnt_access(void);
extern void timer_disable_local(void);

/* Early entry helpers (bsp/early_vectors.S): mtt_e300_install_vectors,
 * arch_boot_entry/arch_el2_boot_init (.init) and arch_core_id (.text). */
extern void mtt_e300_install_vectors(void);

/* U-Boot DTB hand-off: arch_boot_entry saves the boot core's x0 here
 * (physical .init alias). */
extern uint64_t mtt_e300_boot_x0 __attribute__((visibility("hidden")));

/* Parsed platform data (bsp/hw_info_arch.c) */
extern uint64_t mtt_e300_ram_base;
extern uint64_t mtt_e300_ram_size;
extern uint64_t mtt_e300_initrd_base;
extern uint64_t mtt_e300_initrd_size;

#endif
