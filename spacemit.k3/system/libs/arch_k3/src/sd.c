#include <stdint.h>
#include <string.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>

#define K3_INITRD_PADDR 0x130000000ULL
#define K3_INITRD_SIZE (64 * 1024 * 1024)

int32_t k3_sd_init(void) {
    _mmio_base = mmio_map();
    return syscall3(SYS_MEM_MAP, (ewokos_addr_t)_mmio_base + 0x8000,
                    K3_INITRD_PADDR, K3_INITRD_SIZE) ==
                   (ewokos_addr_t)_mmio_base + 0x8000 ? 0 : -1;
}

int32_t k3_sd_read_sector(int32_t sector, void *buf) {
    if(sector < 0 || (uint64_t)(uint32_t)sector * 512 + 512 > K3_INITRD_SIZE)
        return -1;
    memcpy(buf, (const void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), 512);
    return 0;
}

int32_t k3_sd_write_sector(int32_t sector, const void *buf) {
    if(sector < 0 || (uint64_t)(uint32_t)sector * 512 + 512 > K3_INITRD_SIZE)
        return -1;
    memcpy((void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), buf, 512);
    return 0;
}
