#ifndef ORIN_BSP_PCIE_H
#define ORIN_BSP_PCIE_H

#include <stdint.h>

/*
 * Tegra234 PCIe root-complex bring-up + enumeration (C1 WiFi / C4 NVMe /
 * C8 Ethernet).
 *
 * Cold-own mode brings the controller up via BPMP (power/clock/reset) + P2U
 * PHY + appl/DBI config + LTSSM link training, for when UEFI power-gated it
 * after ExitBootServices.  bsp_pcie_find_class() / bsp_pcie_find_device()
 * then program the DesignWare iATU and scan config space through the 256KB
 * config window (non-ECAM), assign the first MEM BAR inside the
 * controller's MMIO window, enable memory/bus-master in the endpoint's
 * command register, and return the CPU-physical address of that BAR so the
 * device driver can map it.  See include/orin_net.h for the address map.
 */

typedef struct {
    uint16_t vendor_id;
    uint16_t device_id;
    uint8_t  bus, dev, func;
    uint32_t class_code;    /* 24-bit base<<16 | sub<<8 | prog-if */
    uint64_t bar0_pci;      /* BAR0 value as seen on the PCI bus */
    uint64_t bar0_phys;     /* CPU physical address of BAR0 (MMIO) */
    uint32_t bar0_size;
    int      bar0_64bit;
    uint16_t command;       /* endpoint PCI command register */
    uint32_t link_speed;    /* negotiated PCIe speed (1..4), 0 unknown */
    uint32_t link_width;    /* negotiated PCIe width (1,2,4), 0 unknown */
} orin_pcie_dev_t;

#define ORIN_PCIE_CTL_C1  0   /* pcie@14100000, M.2 Key-E (WiFi) */
#define ORIN_PCIE_CTL_C4  1   /* pcie@14160000, M.2 Key-M (NVMe), x4 */
#define ORIN_PCIE_CTL_C7  2   /* pcie@141e0000, M.2 Key-M (NVMe), x2 */
#define ORIN_PCIE_CTL_C8  3   /* pcie@140a0000, Ethernet */
#define ORIN_PCIE_CTL_COUNT 4

/* Returns 0 on link up. */
int bsp_pcie_cold_own(int ctl);
/* Root port + endpoint link speed/width, for diagnostics. */
void bsp_pcie_link_info(void);
/* Returns 0 and fills *out when a function with this vendor/device is
 * found; -1 otherwise. */
int bsp_pcie_find_device(int ctl, uint16_t vendor, uint16_t device,
        orin_pcie_dev_t* out);
/* Cold-owns nothing: assumes the controller is already up.  Returns the
 * number of functions with the given 24-bit class code (0..max) and fills
 * out[], assigning each function's first MEM BAR; negative on error. */
int bsp_pcie_find_class(int ctl, uint32_t class_code, orin_pcie_dev_t* out,
        int max);

/* Host-bus owner service (/drivers/orin.nano/pcied).  Publishes an immutable
 * enumeration snapshot; endpoint drivers query it rather than walking ECAM
 * themselves (same ownership model as the qcom pcied). */
#define ORIN_PCIE_SERVICE_NODE   "/dev/pcie0"
#define ORIN_PCIE_CMD_GET_COUNT  0x50430001
#define ORIN_PCIE_CMD_GET_DEVICE 0x50430002

#endif
