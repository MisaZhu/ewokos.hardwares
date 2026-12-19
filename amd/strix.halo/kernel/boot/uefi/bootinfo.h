/* bootinfo.h — UEFI stub 与内核之间的交接协议
 * 与 hardwares/amd/strix.halo/kernel/bsp/x86_bootinfo.h 布局保持一致。
 * 跳转约定: rdi = bootinfo 物理地址 (SysV 第1参)。
 */
#ifndef BOOTINFO_H
#define BOOTINFO_H

#include <stdint.h>

#define BOOTINFO_MAGIC 0x4B4F5745ULL   /* "EWOK" */
#define BOOTINFO_VERSION 5
#define BOOTINFO_MAP_OFFSET 0x100u
#define BOOTINFO_MAP_CAPACITY 0x7F00u
#define BOOTINFO_MADT_OFFSET 0x8000u
#define BOOTINFO_MADT_CAPACITY 0x2000u
#define BOOTINFO_MCFG_OFFSET 0xA000u
#define BOOTINFO_MCFG_CAPACITY 0x4000u
#define BOOTINFO_IVRS_OFFSET 0xE000u
#define BOOTINFO_VFCT_OFFSET 0x1E000u
#define BOOTINFO_TABLE_CAPACITY 0x10000u
#define BOOTINFO_BUFFER_BYTES 0x2E000u

/* UEFI 内存描述符 (与固件 GetMemoryMap 布局一致) */
typedef struct __attribute__((packed)) {
    uint32_t Type;
    uint32_t Pad;
    uint64_t PhysicalStart;
    uint64_t VirtualStart;
    uint64_t NumberOfPages;
    uint64_t Attribute;
} efi_memdesc_t;

typedef struct {
    uint32_t magic;          /* BOOTINFO_MAGIC */
    uint32_t version;        /* 1 */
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
} bootinfo_t;

#endif
