#include "ga10b_client_mem.h"

#include <string.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>

#define GA10B_CLIENT_PHY_FLOOR 0x100000000ULL

static ewokos_addr_t client_mem_vbase(void) {
    static ewokos_addr_t base;
    if (base == 0) {
        sys_info_t info;
        /* Legacy Orin kernels require exactly 504 bytes; newer kernels accept a prefix. */
        enum { legacy_size = 504 };
        _Static_assert(sizeof(info) >= legacy_size &&
                       __builtin_offsetof(sys_info_t, sys_dma) + sizeof(info.sys_dma) <= legacy_size,
                       "legacy sys_info prefix must cover sys_dma");
        memset(&info, 0, sizeof(info));
        int rc = (int)syscall2(SYS_GET_SYS_INFO, (ewokos_addr_t)&info,
                               (ewokos_addr_t)legacy_size);
        if (rc < 0)
            rc = sys_get_sys_info(&info);
        if (rc != 0) {
            klog("ga10b: client_mem sys_get_sys_info failed (sizeof=%u)\n",
                 (uint32_t)sizeof(sys_info_t));
            return 0;
        }
        base = info.sys_dma.v_base + info.sys_dma.size;
        klog("ga10b: client_mem vbase=%llx (dma v=%llx size=%llx)\n",
             (unsigned long long)base,
             (unsigned long long)info.sys_dma.v_base,
             (unsigned long long)info.sys_dma.size);
    }
    return base;
}

int ga10b_client_mem_alloc(uint32_t size, void** va, uint64_t* phy) {
    ewokos_addr_t base = client_mem_vbase();
    if (base == 0)
        return -1;
    ewokos_addr_t p = syscall3(SYS_ALLOC_PHY_CONTIG, size,
            GA10B_CLIENT_PHY_FLOOR, 0);
    if (p == 0) {
        klog("ga10b: client_mem ALLOC_PHY_CONTIG failed size=%u floor=%llx\n",
             size, (unsigned long long)GA10B_CLIENT_PHY_FLOOR);
        return -1;
    }
    ewokos_addr_t v = base + (p - GA10B_CLIENT_PHY_FLOOR);
    if (syscall3(SYS_MEM_MAP_NOCACHE, v, p, size) != v) {
        klog("ga10b: client_mem MAP_NOCACHE failed v=%llx p=%llx size=%u\n",
             (unsigned long long)v, (unsigned long long)p, size);
        syscall1(SYS_FREE_PHY_CONTIG, p);
        return -1;
    }
    memset((void*)v, 0, size);
    *va = (void*)v;
    *phy = p;
    return 0;
}

void ga10b_client_mem_free(void* va, uint32_t size) {
    if (va == NULL)
        return;
    ewokos_addr_t v = (ewokos_addr_t)va;
    ewokos_addr_t p = GA10B_CLIENT_PHY_FLOOR + (v - client_mem_vbase());
    syscall2(SYS_MEM_UNMAP, v, size);
    syscall1(SYS_FREE_PHY_CONTIG, p);
}
