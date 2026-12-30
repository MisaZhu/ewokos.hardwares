#ifndef APPLE_M4_BSP_SDHCI_H
#define APPLE_M4_BSP_SDHCI_H

#include <stdint.h>

/* J604 GL9755 PCIe SD host controller (pci17a0,9755 on port02). */
int bsp_sdhci_init(void);
uint64_t bsp_sdhci_get_block_count(void);
uint32_t bsp_sdhci_get_block_size(void);

#endif
