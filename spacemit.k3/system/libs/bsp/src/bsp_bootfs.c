#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <bsp/bsp_bootfs.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <sysinfo.h>
#include <k3_platform.h>

/* K3 boot-initramfs backend: maps the bootloader-supplied initrd (published
 * in platform_data.initrd_start/size) and serves it read-only from memory.
 * init reads /sbin/core etc. from this image before the persistent rootfs
 * daemon is up, avoiding the slow SD PIO path for early boot files. */

#define K3_BOOTFS_VA 0x60000000ULL
static uint8_t* _bootfs_va;
static uint32_t _bootfs_size;
static uint32_t _bootfs_block_size = 1024;
static int32_t _bootfs_pid = -1;

int bsp_bootfs_map(void) {
    sys_info_t info;
    k3_platform_data_t pd;
    int32_t pid = (int32_t)getpid();
    if (_bootfs_va != NULL && _bootfs_pid == pid)
        return 0;
    if (sys_get_sys_info(&info) != 0)
        return -1;
    memcpy(&pd, info.platform_data, sizeof(pd));
    klog("bootfs: magic=%x initrd=%llx size=%llu\n", pd.magic,
         (unsigned long long)pd.initrd_start, (unsigned long long)pd.initrd_size);
    if (pd.magic != K3_PLATFORM_DATA_MAGIC ||
            pd.initrd_start == 0 || pd.initrd_size == 0)
        return -1;
    ewokos_addr_t ret = syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)K3_BOOTFS_VA,
            (ewokos_addr_t)pd.initrd_start, (ewokos_addr_t)pd.initrd_size);
    klog("bootfs: map ret=%llx\n", (unsigned long long)ret);
    if (ret != (ewokos_addr_t)K3_BOOTFS_VA)
        return -1;
    _bootfs_va = (uint8_t*)(uintptr_t)K3_BOOTFS_VA;
    _bootfs_size = (uint32_t)pd.initrd_size;
    _bootfs_block_size = 1024;
    _bootfs_pid = pid;
    return 0;
}

void bsp_bootfs_unmap(void) {
    if (_bootfs_va != NULL && _bootfs_size != 0)
        (void)syscall3(SYS_MEM_UNMAP, (ewokos_addr_t)K3_BOOTFS_VA,
                (ewokos_addr_t)_bootfs_size, 0);
    _bootfs_va = NULL;
    _bootfs_size = 0;
    _bootfs_block_size = 1024;
    _bootfs_pid = -1;
}

int32_t bsp_bootfs_read_block(int32_t block, void* buf) {
    uint64_t off;
    uint32_t bytes = _bootfs_block_size;
    if (block < 0 || buf == NULL || bytes == 0 || _bootfs_va == NULL)
        return -1;
    off = (uint64_t)(uint32_t)block * bytes;
    if (off + bytes < off || off + bytes > _bootfs_size)
        return -1;
    memcpy(buf, _bootfs_va + off, bytes);
    if (block == 1 && bytes >= 1024) {
        uint32_t log_bs;
        memcpy(&log_bs, _bootfs_va + 1024 + 24, 4);
        if (log_bs <= 6)
            _bootfs_block_size = 1024U << log_bs;
    }
    return 0;
}

int32_t bsp_bootfs_read_blocks(int32_t block, void* buf, uint32_t count) {
    for (uint32_t i = 0; i < count; i++) {
        if (bsp_bootfs_read_block(block + (int32_t)i,
                (uint8_t*)buf + (uint64_t)i * _bootfs_block_size) != 0)
            return -1;
    }
    return 0;
}

int32_t bsp_bootfs_write_block(int32_t block, const void* buf) {
    (void)block; (void)buf;
    return -1;
}

int32_t bsp_bootfs_write_blocks(int32_t block, const void* buf, uint32_t count) {
    (void)block; (void)buf; (void)count;
    return -1;
}