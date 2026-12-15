#ifndef K3_FDT_H
#define K3_FDT_H

#include <stddef.h>
#include <stdint.h>
#include <ewokos_config.h>
#include <k3_platform.h>

#define K3_FDT_MAX_SIZE (256 * 1024)

struct k3_platform_info {
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t timebase_hz;
    uint64_t uart_paddr;
    uint64_t initrd_start;
    uint64_t initrd_end;
    uint64_t aplic_paddr;
    uint64_t aplic_size;
    uint64_t imsic_paddr;
    uint64_t imsic_size;
    uint64_t sdhci_paddr;
    uint64_t sdhci_size;
    uint64_t tcm_paddr;
    uint64_t tcm_size;
    uint32_t tcm_block_size;
    uint64_t rootfs_from_sd;
    k3_platform_data_t net;
    uint32_t enabled_harts;
    char model[64];
};

extern uint64_t k3_boot_hartid;
extern uint64_t k3_boot_fdt_paddr;
extern uint8_t k3_fdt_copy[K3_FDT_MAX_SIZE];
extern int k3_fdt_ready;
extern uint32_t k3_platform_timebase_hz;
extern ewokos_addr_t k3_aplic_base;
extern ewokos_addr_t k3_imsic_base;
extern ewokos_addr_t k3_sdhci_base;

int k3_fdt_parse(const void *fdt, struct k3_platform_info *info);

#endif
