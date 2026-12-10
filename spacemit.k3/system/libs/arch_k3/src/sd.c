#include <stdint.h>
#include <string.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/sys.h>
#include <k3_platform.h>

/* initrd 地址由内核通过平台数据给出(真机上 U-Boot 会重定位,不能硬编码) */
static uint64_t _initrd_paddr;
static uint64_t _initrd_size;

int32_t k3_sd_init(void) {
    sys_info_t info;
    k3_platform_data_t plat;
    if(sys_get_sys_info(&info) != 0)
        return -1;
    memcpy(&plat, info.platform_data, sizeof(plat));
    if(plat.magic != K3_PLATFORM_DATA_MAGIC || plat.initrd_start == 0 ||
       plat.initrd_size == 0)
        return -1;
    _initrd_paddr = plat.initrd_start;
    _initrd_size = plat.initrd_size;
    _mmio_base = mmio_map();
    return syscall3(SYS_MEM_MAP, (ewokos_addr_t)_mmio_base + 0x8000,
                    _initrd_paddr, _initrd_size) ==
                   (ewokos_addr_t)_mmio_base + 0x8000 ? 0 : -1;
}

int32_t k3_sd_read_sector(int32_t sector, void *buf) {
    if(sector < 0 || (uint64_t)(uint32_t)sector * 512 + 512 > _initrd_size)
        return -1;
    memcpy(buf, (const void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), 512);
    return 0;
}

int32_t k3_sd_write_sector(int32_t sector, const void *buf) {
    if(sector < 0 || (uint64_t)(uint32_t)sector * 512 + 512 > _initrd_size)
        return -1;
    memcpy((void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), buf, 512);
    return 0;
}
