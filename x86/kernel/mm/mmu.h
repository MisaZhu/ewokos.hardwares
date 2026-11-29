/*
 * mm/mmu.h — x86 平台 overlay (machines/x86/kernel 位于内核构建 -I 首位,
 * 本文件先于共享 kernel/kernel/include/mm/mmu.h 命中)。
 *
 * 只承载 x86 内核的宏级修正; 共享定义经 #include_next 引入后按需覆盖。
 * 用户态构建不经过本目录 —— 覆盖不得改变内核/用户态共享的 ABI 布局。
 */
#ifndef X86_MMU_OVERLAY_H
#define X86_MMU_OVERLAY_H

/* x86 内核半区布局紧凑: usable RAM 上限 MAX_USABLE_MEM_SIZE(512MB), 直映射
 * 顶端可达 0xA0000000 = MMIO_BASE, 共享的 "直映射之上" 窗口公式没有空隙。
 * 固定窗口: MMIO [0xA0000000,0xA2000000), sys_dma 0xA8000000 起, ramdisk
 * 0xB0000000 / GOP 0xB8000000 / VGA 0xBE000000 / AHCI 0xC0000000。
 * 故把 kmalloc 窗口钉进 MMIO 与 sys_dma 之间的空洞 [0xA2000000,0xA8000000)
 * (96MB, 纯 VA 上限, 按需页填充)。KMALLOC_VA_LIMIT 须在 include_next 之前
 * 定义, 共享 mmu.h 的 #ifndef 才会采纳。 */
#define KMALLOC_VA_LIMIT              0xA8000000
/* 窗口钉在固定空洞, 不随直映射顶端收缩; 0 使共享的 win_cap 落在任何
 * 可能的 allocable top 之上 (x86 usable 上限 512MB < 640MB)。 */
#define KMALLOC_WINDOW_MIN            0

#include_next <mm/mmu.h>

#undef KMALLOC_BASE
#define KMALLOC_BASE                  0xA2000000

/* 页对齐: E820/GOP 上报的内存总量非规整值时 (如 255MB), 未对齐尾数会让
 * KMALLOC_BASE 落在页中间, kmalloc 初始化即 Panic (GPD 实测)。
 * 共享公式对所有平台本也应如此, 暂以 overlay 收敛为 x86 专属 */
#undef ALLOCABLE_PAGE_DIR_SIZE
#define ALLOCABLE_PAGE_DIR_SIZE       (ALIGN_UP(2 * (_sys_info.total_phy_mem_size / KB), PAGE_SIZE))

#endif
