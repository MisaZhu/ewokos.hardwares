/*
 * mm/mmu.h — x86 平台 overlay (hardwares/amd/strix.halo/kernel 位于内核构建 -I 首位,
 * 本文件先于共享 kernel/kernel/include/mm/mmu.h 命中)。
 *
 * 只承载 x86 内核的宏级修正; 共享定义经 #include_next 引入后按需覆盖。
 * 用户态构建不经过本目录 —— 覆盖不得改变内核/用户态共享的 ABI 布局。
 */
#ifndef X86_MMU_OVERLAY_H
#define X86_MMU_OVERLAY_H

/* x86 内核半区布局: usable RAM 上限 MAX_USABLE_MEM_SIZE(64GB), 直映射顶端
 * 可达 P2V(64GB) = MMIO_BASE - phy_offset; MMIO [MMIO_BASE, MMIO_END),
 * sys_dma 紧随 MMIO_END。固定窗口 (fb/VGA/AHCI/ramdisk/NVMe/IOAPIC) 已搬到
 * PML4[1] 的 512GB+ 区域, 与直映射/MMIO 完全分离。
 * kmalloc 主窗口钉在 PML4[1] 低区 [0x8000000000, +96MB) (纯 VA 上限, 按需
 * 页填充)。KMALLOC_VA_LIMIT 须在 include_next 之前定义, 共享 mmu.h 的
 * #ifndef 才会采纳。 */
#define KMALLOC_VA_LIMIT              0x8006000000ULL

#include_next <mm/mmu.h>

#undef KMALLOC_BASE
#define KMALLOC_BASE                  0x8000000000ULL

/* 页对齐: E820/GOP 上报的内存总量非规整值时 (如 255MB), 未对齐尾数会让
 * KMALLOC_BASE 落在页中间, kmalloc 初始化即 Panic (GPD 实测)。
 * 共享公式对所有平台本也应如此, 暂以 overlay 收敛为 x86 专属。
 * 池给直映射 4KB 页表: 每 4KB 物理页一个 8 字节 PTE = 2 * total/KB 字节;
 * 中间级页表 (每 GB 一个 PD + PDPT) 也从同一池取, 另加 1MB 余量 (64GB
 * 直映射约需 128MB 叶表 + 256KB PD, 余量充足)。 */
#undef ALLOCABLE_PAGE_DIR_SIZE
#define ALLOCABLE_PAGE_DIR_SIZE       \
	(ALIGN_UP(2 * (_sys_info.total_phy_mem_size / KB) + (1*MB), PAGE_SIZE))

/* Early page-table pool. set_kernel_vm() builds every kernel mapping from it
 * before the allocator is up, and it does NOT check map_pages()'s return: a
 * short pool silently leaves holes and the CR3 switch then faults. At 512MB
 * the kernel image + kmalloc boot + allocable page dir + mmio + the fixed
 * windows fit the 256KB (64-page) default. At 16GB the direct map needs no
 * more (it is built later, from ALLOCABLE_PAGE_DIR), but the fixed windows
 * moved to PML4[1] (fresh PDPT + 2 PDs) and mmio.v_base to PML4[2] (fresh
 * PDPT + PD + 16 PTs), which pushes the total to ~66 pages - just over the
 * pool.
 *
 * The pool sits right after the kernel image and kalloc_append() writes its
 * free-list nodes while still on boot_pml4, so it must stay inside what
 * boot_pd_high's page tables map (VA 0x80000000..0x805FFFFF, see boot.S).
 * Growing the image - e.g. sys_info_t going to a fixed 4096 bytes - pushes
 * _kernel_end up, and at 4MB the pool end crossed 0x80600000 and the kernel
 * reset in a loop. 2MB (512 pages) still leaves ~7x the need and ~1.5MB of
 * headroom for the image to grow: at 64GB, set_kernel_vm() needs ~65 PTs for
 * the 129MB allocable page-dir pool, ~34 for the 68MB kmalloc bootstrap, ~16
 * for MMIO and a handful for the kernel image/fixed windows (well under 200). */
#undef KERNEL_PAGE_DIR_SIZE
#define KERNEL_PAGE_DIR_SIZE          (2*MB)

#endif
