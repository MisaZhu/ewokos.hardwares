/*
 * apple_m4_platform.h - shared constants and hand-off structures for the
 * Apple M4 family (T8132): Mac mini (Mac16,10 / J773g) and MacBook Pro
 * 14-inch (Mac16,1 / J604AP).  APPLE_M4_MACBOOKPRO selects the few
 * board-specific values; everything else is the shared T8132 baseline.
 *
 * Included by both the UEFI loader (efi/) and the EwokOS kernel (kernel/).
 * Keep in sync with the captured device tree / memory map documented in
 * docs/apple-m4-hardware.md.
 */
#ifndef APPLE_M4_PLATFORM_H
#define APPLE_M4_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- QEMU virt validation variant ------------------------------------ */
#ifdef APPLE_M4_QEMU_TEST
/* Matches qemu-system-aarch64 -M virt,gic-version=2 -m 1024 so the same
 * loader/kernel/ramfs chain can be exercised offline before real hardware. */
#define APPLE_M4_RAM_BASE          0x40000000ULL
#define APPLE_M4_RAM_SIZE          0x40000000ULL
#define APPLE_M4_KERNEL_PHYS       0x48080000ULL
#define APPLE_M4_BOOTINFO_PHYS     (APPLE_M4_KERNEL_PHYS - 0x10000ULL)
#define APPLE_M4_BOOTINFO_SIZE     0x10000ULL
#define APPLE_M4_EFI_IO_PHYS       (APPLE_M4_BOOTINFO_PHYS - 0x4000ULL)
#define APPLE_M4_EFI_IO_SIZE       0x4000ULL
#define APPLE_M4_EARLY_WIN_BASE    0x48000000ULL
#define APPLE_M4_EARLY_WIN_SIZE    (64ULL * 1024 * 1024)
#define APPLE_M4_AIC_PHYS          0ULL
#define APPLE_M4_AIC_SIZE          0ULL
#define APPLE_M4_AIC_EVENT_OFF     0ULL
#define APPLE_M4_WDT_PHYS          0ULL
#define APPLE_M4_WDT_SIZE          0ULL
#define APPLE_M4_WDT_REF_HZ        24000000ULL
#define APPLE_M4_UART_PHYS         0x09000000ULL
#define APPLE_M4_UART_SIZE         0x1000ULL
#define APPLE_M4_UART_IRQ          33u
#define APPLE_M4_MMIO_PHY          0x08000000ULL
#define APPLE_M4_MMIO_SIZE         0x02000000ULL /* GIC + PL011 (0x09000000) */
#define APPLE_M4_WDT_WIN_OFF       0x00200000ULL
#define APPLE_M4_UART_WIN_OFF      0x04000000ULL
#define APPLE_M4_FB_WIN_OFF        0x05000000ULL
#define APPLE_M4_FB_MAX_SIZE       (16ULL * 1024 * 1024)
#define APPLE_M4_FB_DEFAULT_PHYS   0ULL
#define APPLE_M4_FB_DEFAULT_W      0u
#define APPLE_M4_FB_DEFAULT_H      0u
#define APPLE_M4_FB_DEFAULT_PITCH  0u
#define APPLE_M4_BOOTINFO_MAGIC    0x42344d41u
#define APPLE_M4_BOOTINFO_VERSION  6
#define APPLE_M4_MAX_CPUS          10
#else
/* ---- physical memory -------------------------------------------------- */

/*
 * First System RAM page reported by /proc/iomem and the DT memory node.
 * EwokOS maps KERNEL_BASE linearly onto this base (phy_offset = RAM_BASE).
 */
#define APPLE_M4_RAM_BASE          0x10001384000ULL
#define APPLE_M4_RAM_SIZE          0x3df51c000ULL

/*
 * Fixed kernel load address chosen inside the DRAM span. The UEFI loader
 * verifies this range is EfiConventionalMemory before copying KERNEL.BIN
 * and fails closed (arms the watchdog and returns to Linux) otherwise.
 */
#define APPLE_M4_KERNEL_PHYS       (APPLE_M4_RAM_BASE + 0x10000000ULL)
/*
 * The 256 MiB prefix below the fixed kernel load address is ordinary System
 * RAM in Apple's DT memory node and the UEFI map (only the SPI flash window
 * below is DT-reserved); on the MacBook Pro it is reclaimed by
 * arch_allocable_phy_base().
 */
#define APPLE_M4_FLASH_PHYS        0x1000290c000ULL
#define APPLE_M4_FLASH_SIZE        0x70000ULL
#define APPLE_M4_BOOTINFO_PHYS     (APPLE_M4_KERNEL_PHYS - 0x10000ULL)
#define APPLE_M4_BOOTINFO_SIZE     0x10000ULL
/* Dedicated identity page for UEFI RuntimeServices call arguments (SetVariable
 * name/guid/data live here, below the bootinfo page). */
#define APPLE_M4_EFI_IO_PHYS       (APPLE_M4_BOOTINFO_PHYS - 0x4000ULL)
#define APPLE_M4_EFI_IO_SIZE       0x4000ULL

/* Early bootstrap identity window (64MB aligned) covering bootinfo + kernel. */
#define APPLE_M4_EARLY_WIN_BASE    ((APPLE_M4_KERNEL_PHYS & ~0x3ffffffULL))
#define APPLE_M4_EARLY_WIN_SIZE    (64ULL * 1024 * 1024)

/* ---- MMIO windows ----------------------------------------------------- */

/* AICv3 core + event registers: event sits at +0x40000 inside the core span. */
#define APPLE_M4_AIC_PHYS          0x381000000ULL
#define APPLE_M4_AIC_SIZE          0x1cc000ULL
#define APPLE_M4_AIC_EVENT_OFF     0x40000ULL

/* Apple SoC watchdog (WD1 used for the guarded debug loop). */
#define APPLE_M4_WDT_PHYS          0x3882b0000ULL
#define APPLE_M4_WDT_SIZE          0x4000ULL
#define APPLE_M4_WDT_REF_HZ        24000000ULL

/* Apple S5L UART (no external debug header on these boards). */
#define APPLE_M4_UART_PHYS         0x3ad200000ULL
#define APPLE_M4_UART_SIZE         0x1000ULL
#define APPLE_M4_UART_IRQ          1046u

/*
 * Kernel linear MMIO window published via _sys_info.mmio: maps AIC core+event
 * only. Watchdog/UART/framebuffer get dedicated windows in the 128MB MMIO
 * virtual slot (offsets below).
 */
#define APPLE_M4_MMIO_PHY          APPLE_M4_AIC_PHYS
#define APPLE_M4_MMIO_SIZE         APPLE_M4_AIC_SIZE
#define APPLE_M4_WDT_WIN_OFF       0x00200000ULL
#define APPLE_M4_UART_WIN_OFF      0x00300000ULL
#define APPLE_M4_FB_WIN_OFF        0x00400000ULL
#ifdef APPLE_M4_MACBOOKPRO
/* 14" MacBook Pro panel 3024x1964x4 is ~24 MiB; 28 MiB fits before scratch at 0x02000000. */
#define APPLE_M4_FB_MAX_SIZE       (28ULL * 1024 * 1024)
#else
#define APPLE_M4_FB_MAX_SIZE       (16ULL * 1024 * 1024)
#endif

/* ---- Apple AGX GPU (M4 T8132 / G16G) hardware windows ---------------- */
#define APPLE_M4_GPU_SGX_PHYS      0x300000000ULL
#define APPLE_M4_GPU_SGX_SIZE      0x1010000ULL  /* 16 MiB + 64 KiB register banks */
#define APPLE_M4_GPU_ASC_PHYS      0x302600000ULL
#define APPLE_M4_GPU_ASC_SIZE      0x9000ULL     /* ASC control + mailbox @ +0x8000 */
#define APPLE_M4_GPU_PMGR_PHYS     0x380700000ULL
#define APPLE_M4_GPU_PMGR_SIZE     0x14000ULL
#define APPLE_M4_GPU_PMGR_GFX_OFF  0x250ULL      /* power-controller@250 label gfx */
#define APPLE_M4_GPU_FW_PHYS       0x10001150000ULL
#define APPLE_M4_GPU_FW_SIZE       0x13c000ULL   /* gpu-firmware carveout (no-map) */
#define APPLE_M4_GPU_UAT_TTBS_PHYS 0x103fffb8000ULL
#define APPLE_M4_GPU_UAT_PT_PHYS   0x103fff78000ULL
#define APPLE_M4_GPU_UAT_PT_SIZE   0x40000ULL
#define APPLE_M4_GPU_UAT_L2_PHYS   0x103fff74000ULL
#define APPLE_M4_GPU_HANDOFF_PHYS  0x103fff70000ULL
#define APPLE_M4_GPU_UAT_PAGE_SIZE 0x4000ULL
#define APPLE_M4_GPU_FW_COMPAT_MAJ 0x1aU
#define APPLE_M4_GPU_FW_COMPAT_MIN 0x06U
#define APPLE_M4_GPU_FW_COMPAT_PAT 0x02U

/* Firmware simple-framebuffer fallback (DT /chosen/framebuffer@103e5300000). */
#define APPLE_M4_FB_DEFAULT_PHYS   0x103e5300000ULL
#define APPLE_M4_FB_DEFAULT_W      640u
#define APPLE_M4_FB_DEFAULT_H      1136u
#define APPLE_M4_FB_DEFAULT_PITCH  2560u

/* ---- bootinfo hand-off (loader -> kernel) ----------------------------- */

#define APPLE_M4_BOOTINFO_MAGIC    0x42344d41u /* "AM4B" little-endian */
#define APPLE_M4_BOOTINFO_VERSION  6

#endif /* APPLE_M4_QEMU_TEST */

#define APPLE_M4_MAX_CPUS          10

/* Small framebuffer-geometry handoff page between displayd and ttyd,
 * excluded from the kernel allocator. */
#define APPLE_M4_SCRATCH_SIZE      0x4000ULL
#define APPLE_M4_FB_MIN_SIZE       0x854000ULL
#define APPLE_M4_SCRATCH_PHYS      0x10200000000ULL
#define APPLE_M4_SCRATCH_WIN_OFF   0x02000000ULL

typedef struct {
    uint32_t type;
    uint32_t pad;
    uint64_t phys_start;
    uint64_t virt_start;
    uint64_t pages;
    uint64_t attr;
} apple_m4_efi_memdesc_t;

#define APPLE_M4_MEM_USABLE(t) \
    ((t) == 1 || (t) == 2 || (t) == 3 || (t) == 4 || \
     (t) == 7 || (t) == 13)

#define APPLE_M4_MAX_RESV 32

#define APPLE_M4_FB_GEOM_MAGIC     0x4D344642u /* "M4FB" */
#define APPLE_M4_FB_FMT_W30R       0x30u       /* DCP FMT_w30r (RGB30) */
#define APPLE_M4_FB_FMT_BGRA       0x20u       /* DCP FMT_BGRA (raw ARGB8888) */
#define APPLE_M4_SMP_SCRATCH_MAGIC 0x534d5031u /* "SMP1" */

typedef struct {
    uint32_t fb_magic;    /* APPLE_M4_FB_GEOM_MAGIC once displayd set a mode */
    uint32_t fb_w;
    uint32_t fb_h;
    uint32_t fb_pitch;
    uint32_t fb_bpp;
    uint32_t fb_format;
    uint32_t fb_owner;    /* 1 once displayd owns the framebuffer console */
    uint32_t smp_magic;
    uint32_t smp_cpu_count;
    uint32_t smp_boot_stage;
    uint32_t smp_ap_stage[APPLE_M4_MAX_CPUS];
    uint32_t smp_ap_active[APPLE_M4_MAX_CPUS];
    uint32_t smp_start_state[APPLE_M4_MAX_CPUS];
    uint64_t smp_slot_before[APPLE_M4_MAX_CPUS];
    uint64_t smp_slot_after[APPLE_M4_MAX_CPUS];
    uint64_t smp_cpu_mpidr[APPLE_M4_MAX_CPUS];
    uint64_t smp_cpu_release[APPLE_M4_MAX_CPUS];
    uint32_t smp_prev_valid;
    uint32_t smp_prev_boot_stage;
    uint32_t smp_prev_ap_stage[APPLE_M4_MAX_CPUS];
    uint32_t smp_prev_ap_active[APPLE_M4_MAX_CPUS];
    uint32_t smp_prev_start_state[APPLE_M4_MAX_CPUS];
    uint64_t smp_prev_slot_before[APPLE_M4_MAX_CPUS];
    uint64_t smp_prev_slot_after[APPLE_M4_MAX_CPUS];
} apple_m4_scratch_t;

typedef struct {
    uint64_t base;
    uint64_t size;
} apple_m4_resv_t;

typedef struct {
    uint32_t magic;
    uint32_t version;

    uint64_t ram_base;
    uint64_t ram_size;

    uint64_t fb_addr;
    uint32_t fb_width;
    uint32_t fb_height;
    uint32_t fb_pitch;
    uint32_t fb_bpp;
    uint32_t fb_format;        /* 0=RGB, 1=BGR, 2=BitMask (UEFI GOP) */
    uint32_t fb_red_mask;      /* GOP PixelInformation[] for BitMask */
    uint32_t fb_green_mask;
    uint32_t fb_blue_mask;

    uint64_t rd_base;          /* INITRAMFS.IMG copied into RAM */
    uint64_t rd_size;
    uint32_t rd_flags;
    uint32_t boot_source;

    uint64_t kernel_phys;
    uint64_t kernel_size;

    uint64_t memmap_addr;
    uint32_t memmap_count;
    uint32_t memmap_dsize;

    uint32_t resv_count;
    uint32_t serial_flags;

    uint64_t dtb_addr;
    uint64_t dtb_size;

    /* UEFI runtime pointers (physical; runtime regions are identity-mapped
     * by the kernel to support persistent EFI-variable debug logging). */
    uint64_t efi_system_table;
    uint64_t efi_runtime_services;

    apple_m4_resv_t resv[APPLE_M4_MAX_RESV];

    char model[32];

    uint8_t eth_mac[6];
    uint8_t wifi_mac[6];
    uint8_t bt_mac[6];
    uint8_t eth_pci_bus;
    uint8_t eth_pci_bus_end;

    uint32_t cpu_count;
    uint32_t _pad_cpu;
    uint64_t cpu_mpidr[APPLE_M4_MAX_CPUS];
    uint64_t cpu_release[APPLE_M4_MAX_CPUS];
} apple_m4_bootinfo_t;

/* ---- user-space platform data (sys_info.platform_data) ---------------- */

typedef struct {
    uint64_t phy_base;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;      /* bytes per line */
    uint32_t bpp;
    uint32_t format;     /* UEFI GOP PixelFormat */
    uint32_t red_mask;
    uint32_t green_mask;
    uint32_t blue_mask;
    uint64_t size;       /* usable framebuffer bytes (kernel-clamped) */
} apple_m4_fb_info_t;

typedef struct {
    uint32_t size;
    uint32_t flags;
    uint64_t phy_base;
    uint32_t boot_source;
    uint32_t _pad;
} apple_m4_rd_info_t;

#define APPLE_M4_RD_FLAG_BOOT_ONLY  (1u << 0)

#define APPLE_M4_BOOT_SOURCE_UNKNOWN 0u
#define APPLE_M4_BOOT_SOURCE_ESP     1u

typedef struct {
    apple_m4_fb_info_t fb;
    apple_m4_rd_info_t rd;
    uint8_t eth_mac[6];
    uint8_t wifi_mac[6];
    uint8_t bt_mac[6];
    uint8_t eth_pci_bus;
    uint8_t eth_pci_bus_end;
    uint64_t dtb_addr;
    uint32_t dtb_size;
    uint32_t _pad_dtb;
} apple_m4_platform_data_t;

/* ---- kernel-internal helpers (implemented in kernel/bsp) -------------- */

extern apple_m4_bootinfo_t* apple_m4_bootinfo(void);
extern int apple_m4_serial_on;
extern uint64_t apple_m4_ramdisk_base;
extern uint64_t apple_m4_ramdisk_size;
extern uint32_t apple_m4_ramdisk_flags;
extern uint64_t apple_m4_fb_base;
extern uint64_t apple_m4_fb_size;

extern void apple_m4_dbg_putc(char c);
extern void apple_m4_dbg_puts(const char* s);
extern void apple_m4_dbg_hex(uint64_t v);
extern void apple_m4_dbg_dec(uint64_t v);

#ifdef __cplusplus
}
#endif

#endif
