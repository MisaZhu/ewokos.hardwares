#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <mm/mmu.h>
#include <mm/kalloc.h>
#include <kstring.h>

#ifdef KERNEL_SMP
#include <kernel/core.h>
#endif

ewokos_addr_t _core_base_offset = 0;


void sys_info_init_arch(void) {
    memset(&_sys_info, 0, sizeof(sys_info_t));
    _core_base_offset =  0x01000000;

    strcpy(_sys_info.machine, "virt");
    strcpy(_sys_info.arch, "risc-v rv64");
    _sys_info.phy_offset = 0x80000000;
    _sys_info.vector_base = 0x81000000;
    /* 512MB: riscv rebuilds the full kernel VM per process (~2MB of page
       tables each with the 512MB initrd window), so the GUI daemon set
       exhausts a 128MB pool within a few dozen forks. QEMU backs 3G. */
    _sys_info.total_phy_mem_size = 512*MB;
    _sys_info.total_usable_mem_size = _sys_info.total_phy_mem_size;
    _sys_info.mmio.phy_base = 0x10000000;
    /* 2MB covers the virtio-mmio transports (0x10001000..0x10008000) and
       the fw_cfg block (0x10100000) that ramfb setup needs; user drivers
       map sub-ranges via mmio_map_offset(), bounded by this size. */
    _sys_info.mmio.size = 2*MB;

    /* sys_dma is a DMA-reachable range constraint published by
       sys_info_config() over general RAM, not a reserved pool: keep the
       whole top of RAM allocable (the old 256KB carve-out was dead weight,
       publish_sys_dma_range() overwrote phy_base/size anyway). */
    _sys_info.allocable_phy_mem_top = _sys_info.phy_offset +
            _sys_info.total_usable_mem_size;

#ifdef KERNEL_SMP
    _sys_info.cores = get_cpu_cores();
#else
    _sys_info.cores = 1;
#endif
}

/* VA layout above the direct map: MMIO window 0xC0000000+2MB, then the
   demand-mapped identity sys_dma window from DMA_V_BASE (0xC0200000) up to
   DMA_V_BASE + the DMA-reachable RAM span (~0xDF8xxxxx with the default
   whole-RAM contig range, no contig_phy_range override needed). The fixed
   512MB initrd window therefore lives at 0xF0000000, clear of both. */
#define INITRD_RAM_VADDR 0xF0000000
#define INITRD_RAM_PADDR 0xE0000000
/* 512MB: must cover the whole root_riscv.img QEMU loads at 0xe0000000
   (make sd in ../system builds a 512MB image); QEMU runs with 3G RAM so
   the image fits below the RAM top with headroom. */
#define INITRD_RAM_SIZE	0x20000000

void arch_vm(page_dir_entry_t* vm) {
    /* cast before adding: 0xE0000000 + 0x20000000 overflows 32-bit int
       arithmetic to 0, which would make map_pages() a silent no-op */
    map_pages(vm, INITRD_RAM_VADDR, INITRD_RAM_PADDR,
            (ewokos_addr_t)INITRD_RAM_PADDR + INITRD_RAM_SIZE, AP_RW_D, PTE_ATTR_WRBACK);
}

void kalloc_arch(void) {
    kalloc_append(P2V(_sys_info.allocable_phy_mem_base), P2V(_sys_info.allocable_phy_mem_top));
}
