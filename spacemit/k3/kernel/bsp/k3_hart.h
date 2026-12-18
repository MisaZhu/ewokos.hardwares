#ifndef K3_HART_H
#define K3_HART_H

#include <sysinfo.h>

/* Per-hart capacity ceiling: alias the kernel-wide MAX_CORE_NUM so the
 * ready/IPI arrays stay in lockstep with CPU_MAX_CORES. Current silicon:
 * 8 X100 (hart 0-7, general scheduler) + 8 A100 (hart 8-15, AI domain);
 * K3_X100_CORES is that physical split, not a capacity limit. */
#define K3_HART_MAX MAX_CORE_NUM
#define K3_X100_CORES 8
#define K3_HART_STACK_SIZE (16 * 1024)

/* Physical hart ceiling of the silicon (8 X100 + 8 A100). Structures that
 * are indexed by PHYSICAL hart id before the allocator is up (per-hart IRQ
 * stacks, boot page tables) and the non-scheduler A100 worker stacks are
 * sized by this, not by the K3_HART_MAX capacity ceiling. Scheduler SVC
 * stacks are kmalloc'd at boot from the actual core count. */
#define K3_HART_PHYS_MAX 16
#define K3_A100_HARTS (K3_HART_PHYS_MAX - K3_X100_CORES)

#endif
