#ifndef BSP_SDHCI_H
#define BSP_SDHCI_H

#include <stdint.h>

/* SD Host Controller (SDHCI) PCI backend for the generic sd block layer.
 * Verified against the QEMU sdhci-pci model; standard SDHCI hosts use the
 * same register map.  The Strix Halo on-board reader is a Realtek RTS525A
 * (rtsx), which is NOT SDHCI and needs a separate driver. */
int bsp_sdhci_init(void);
uint64_t bsp_sdhci_get_block_count(void);
uint32_t bsp_sdhci_get_block_size(void);

#endif