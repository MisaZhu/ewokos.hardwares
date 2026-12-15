#ifndef K3_PLATFORM_H
#define K3_PLATFORM_H

#include <stdint.h>

#define K3_PLATFORM_DATA_MAGIC 0x4b335454U
#define K3_PLATFORM_DATA_VERSION 4U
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
    /* 真机上 initrd 由 U-Boot 重定位,地址不固定,必须由内核告诉用户态 */
    uint64_t initrd_start;
    uint64_t initrd_size;
    /* SD 卡启动:内核 sd_init() 决定 rootfs 来源后发布,用户态 sdfsd 据此
       选择物理 SDHCI 或 initrd 包装 */
    uint64_t sdhci_paddr;
    uint32_t rootfs_on_sd;
    uint32_t reserved3;
    /* A100 mailbox/code 窗的实际物理地址:内核 BSS 符号地址随布局漂移,
       必须由内核发布,用户态不得硬编码(否则映射错址回退 sim) */
    uint64_t a100_mbox_paddr;
    uint64_t a100_code_paddr;
    /* SpacemiT K3 A100 TCM (Tightly Coupled Memory) 物理区 (FDT 发现,
       向后兼容 v4:旧内核此 16 字节为 0,用户态自动回退 DRAM).
       K3 A100 标配 8 x 384 KiB = 3 MiB (harts 8..15 每核一块). */
    uint64_t tcm_paddr;
    uint32_t tcm_size;
    uint32_t tcm_block_size;
} k3_platform_data_t;

typedef char k3_platform_data_size_check[(sizeof(k3_platform_data_t) == 128) ? 1 : -1];

#endif
