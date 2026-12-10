#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <ewoksys/proc.h>
#include <k3_platform.h>

static __thread uint32_t smp_tls_slot;

static void *smp_worker(void *arg) {
    int id = (int)(long)arg;
    smp_tls_slot = (uint32_t)id + 1;
    for(int j = 0; j < 32; j++) {
        void *work = malloc(16 * 1024);
        if(work == NULL)
            return (void *)1;
        memset(work, (id + j) & 0xff, 16 * 1024);
        free(work);
    }
    if(smp_tls_slot != (uint32_t)id + 1)
        return (void *)2;
    procinfo_t child;
    int tid = (int)syscall0(SYS_GET_THREAD_ID);
    if(proc_info(tid, &child) == 0)
        klog("[K3-QEMU] SMP worker id=%d core=%u\n", id, child.core);
    return NULL;
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;
    sys_info_t info;
    sys_state_t state;
    if(sys_get_sys_info(&info) == 0) {
        klog("[K3-QEMU] user init online machine=%s cores=%d page=%d\n",
             info.machine, info.cores, info.page_size);
        k3_platform_data_t platform;
        memcpy(&platform, info.platform_data, sizeof(platform));
        if(platform.magic == K3_PLATFORM_DATA_MAGIC &&
           platform.version == K3_PLATFORM_DATA_VERSION)
            klog("[K3-QEMU] GMAC metadata base=0x%llx phy=%u irq=%u mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                 (unsigned long long)platform.gmac_paddr, platform.phy_addr,
                 platform.gmac_irq, platform.mac[0], platform.mac[1],
                 platform.mac[2], platform.mac[3], platform.mac[4],
                 platform.mac[5]);
    } else {
        klog("[K3-QEMU] user init online; sysinfo unavailable\n");
    }
    void *page = malloc(64 * 1024);
    if(page != NULL) {
        memset(page, 0xa5, 64 * 1024);
        klog("[K3-QEMU] user heap ok addr=%p\n", page);
        free(page);
    } else {
        klog("[K3-QEMU] user heap allocation failed\n");
    }
    enum { SMP_WORKERS = 4 };
    pthread_t workers[SMP_WORKERS];
    int created = 0;
    for(int i = 0; i < SMP_WORKERS; i++) {
        if(pthread_create(&workers[i], NULL, smp_worker, (void *)(long)i) != 0)
            break;
        created++;
    }
    int joined = 0;
    for(int i = 0; i < created; i++) {
        void *result = NULL;
        if(pthread_join(workers[i], &result) == 0 && result == NULL)
            joined++;
    }
    if(created == SMP_WORKERS && joined == SMP_WORKERS) {
        klog("[K3-QEMU] SMP thread stress ok threads=%d\n", joined);
        klog("[K3-QEMU] SMP TLS ok threads=%d\n", joined);
    } else
        klog("[K3-QEMU] SMP thread stress failed created=%d joined=%d\n",
             created, joined);

    syscall1(SYS_GET_SYS_STATE, (ewokos_addr_t)&state);
    uint64_t start = state.kernel_usec;
    usleep(1100000);
    syscall1(SYS_GET_SYS_STATE, (ewokos_addr_t)&state);
    klog("[K3-QEMU] timer delta=%llu usec\n",
         (unsigned long long)(state.kernel_usec - start));
    for(;;)
        usleep(1000000);
}
