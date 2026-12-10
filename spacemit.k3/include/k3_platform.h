#ifndef K3_PLATFORM_H
#define K3_PLATFORM_H

#include <stdint.h>

#define K3_PLATFORM_DATA_MAGIC 0x4b335454U
#define K3_PLATFORM_DATA_VERSION 1U
#define K3_PHY_MODE_RGMII 1U

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint64_t gmac_paddr;
    uint64_t apmu_paddr;
    uint32_t gmac_size;
    uint32_t ctrl_offset;
    uint32_t dline_offset;
    uint32_t phy_addr;
    uint32_t gmac_irq;
    uint32_t phy_mode;
    uint32_t tx_phase;
    uint32_t rx_phase;
    uint8_t mac[6];
    uint8_t reserved[2];
} k3_platform_data_t;

typedef char k3_platform_data_size_check[(sizeof(k3_platform_data_t) == 64) ? 1 : -1];

#endif
