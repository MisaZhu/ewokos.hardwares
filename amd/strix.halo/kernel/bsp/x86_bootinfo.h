/* x86_bootinfo.h — 内核侧 bootinfo 交接协议 (UEFI stub → 内核)
 * 与 hardwares/amd/strix.halo/kernel/boot/uefi/bootinfo.h 布局保持一致 (wire format);
 * 内核侧经 hw_info_arch.c 的 x86_parse_bootinfo() 消费。
 */
#ifndef X86_BOOTINFO_H
#define X86_BOOTINFO_H

#include <stdint.h>
#include <x86_acpi.h>
#include <x86_iommu.h>

#define X86_BOOTINFO_MAGIC   0x4B4F5745ULL   /* "EWOK" */
#define X86_BOOTINFO_VERSION 5
#define X86_BOOTINFO_MAP_OFFSET 0x100u
#define X86_BOOTINFO_MAP_CAPACITY 0x7F00u
#define X86_BOOTINFO_MADT_OFFSET 0x8000u
#define X86_BOOTINFO_MADT_CAPACITY 0x2000u
#define X86_BOOTINFO_MCFG_OFFSET 0xA000u
#define X86_BOOTINFO_MCFG_CAPACITY 0x4000u
#define X86_BOOTINFO_IVRS_OFFSET 0xE000u
#define X86_BOOTINFO_VFCT_OFFSET 0x1E000u
#define X86_BOOTINFO_TABLE_CAPACITY 0x10000u
#define X86_BOOTINFO_BUFFER_BYTES 0x2E000u

/* UEFI 内存描述符 (与固件 GetMemoryMap 布局一致) */
typedef struct __attribute__((packed)) {
    uint32_t Type;
    uint32_t Pad;
    uint64_t PhysicalStart;
    uint64_t VirtualStart;
    uint64_t NumberOfPages;
    uint64_t Attribute;
} x86_efi_memdesc_t;

/* Only post-EBS loader/boot-services/conventional RAM is reclaimable. */
#define X86_EFI_MEM_USABLE(t) ((t) == 1 || (t) == 2 || (t) == 3 || (t) == 4 || (t) == 7)

typedef struct {
    uint32_t magic;          /* X86_BOOTINFO_MAGIC */
    uint32_t version;        /* X86_BOOTINFO_VERSION */
    /* EFI 内存映射 (ExitBootServices 前最后一份) */
    uint64_t memmap_addr;
    uint64_t memmap_count;
    uint64_t memmap_dsize;
    /* GOP 线性帧缓冲 */
    uint64_t fb_addr;
    uint32_t fb_width;
    uint32_t fb_height;
    uint32_t fb_pitch;       /* 字节/行 */
    uint32_t fb_bpp;
    /* 杂项 */
    uint64_t kernel_phys_base;
    uint64_t firmware_rev;   /* UEFI 2.70 -> 0x00020046 */
    /* v2: ACPI MADT 表拷贝 (内核恒等映射 <1GB 可读) */
    uint64_t madt_addr;
    uint32_t madt_len;
    uint32_t _pad_v2;
    /* v3: 内存盘 rootfs (UEFI stub 在 EBS 前拷入 RAM 的 ROOTFS.IMG,
     * 0=未提供, 如 kernel.hdd 磁盘引导) */
    uint64_t rd_base;
    uint64_t rd_size;
    uint64_t mcfg_addr;
    uint32_t mcfg_len;
    uint32_t _pad_v4;
    uint64_t ivrs_addr;
    uint32_t ivrs_len;
    uint32_t _pad_ivrs;
    uint64_t vfct_addr;
    uint32_t vfct_len;
    uint32_t _pad_vfct;
} x86_bootinfo_t;

/* 内存盘 rootfs 物理区间 (bootinfo v3; 定义于 hw_info_arch.c,
 * 0 = 未提供。bsp/sd.c 与 x86_parse_bootinfo 均消费) */
extern uint64_t x86_rd_base;
extern uint64_t x86_rd_size;
int32_t x86_pci_ecam_get_info(x86_pci_ecam_info_t *info);
int32_t x86_acpi_get_table(uint32_t table, const uint8_t **data, uint32_t *length);
int32_t x86_iommu_get_boot_snapshot(x86_iommu_snapshot_t *snapshot);
int32_t x86_physical_ram_check(uint64_t address, uint64_t bytes);

/* 内存盘内核态访问窗口: PDPT[3] (0xC0000000-0xFFFFFFFF) 的空闲区,
 * 2MB 大页直映射 (x86_map_ramdisk_vm)。放 0xC4000000 (PD idx 32): 避开
 * AHCI 0xC0000000(2MB), 向上到 NVMe 0xE0000000 有 448MB 净空, 容纳 256MB
 * 级 rootfs 镜像。不再放 PDPT[2] 0xB0000000 —— 那里只有 128MB 就压到 GOP
 * fb 0xB8000000 / VGA 文本 0xBE000000, 镜像 >128MB 时 x86_map_ramdisk_vm
 * 的 2MB supervisor 大页会覆写 VGA 的 PT 指针, 用户态 vgacond 读 0xBE000000
 * 触发保护违例 (present+user+read #PF) 而 nested abort。 */
#define X86_RAMDISK_VA_BASE  0x8022000000ULL
#define X86_RAMDISK_VA(off)  (X86_RAMDISK_VA_BASE + (ewokos_addr_t)(off))

#endif
