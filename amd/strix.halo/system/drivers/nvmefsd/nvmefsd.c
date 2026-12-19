#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <sd/sd.h>
#include <ext3/ext3fs.h>
#include <bsp/bsp_nvme.h>
#include <sysinfo.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

#define NVME_FS_BUFFER_SIZE (64 * 1024 * 1024)

/* A present AHCI controller does not prove that it owns the root disk, and
 * an initramfs boot (boot_storage == RAMDISK) may have already switchrooted
 * to the NVMe rootfs: re-initialising the controller under sdfsd -n would
 * reset its queues. */
static bool nvme_data_disk_allowed(void) {
    mount_t mnt;
    char dev[FS_FULL_NAME_MAX];
    if(vfs_get_mount_by_fname("/", &mnt, dev, sizeof(dev)) == 0 &&
            strncmp(mnt.desc, "rootfs:nvme", 11) == 0)
        return false;
    sys_info_t sysinfo = {0};
    syscall2(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo, sizeof(sysinfo));
    const x86_platform_data_t *pd = x86_platform_data_of(sysinfo);
    return pd->boot_storage == X86_BOOT_STORAGE_RAMDISK ||
           pd->boot_storage == X86_BOOT_STORAGE_ATA ||
           pd->boot_storage == X86_BOOT_STORAGE_AHCI;
}

static int32_t nvme_read_blocks(int32_t block, void *buf, uint32_t count) {
    return sd_read_blocks(block, buf, count);
}

static int32_t nvme_write_blocks(int32_t block, const void *buf, uint32_t count) {
    return sd_write_blocks(block, buf, count);
}

static uint32_t dir_block_count(ext3_t *ext3, const EXT3_INODE *inode) {
    uint32_t block_size = ext3_block_size(ext3);
    if(inode->i_size == 0)
        return 0;
    return (inode->i_size + block_size - 1) / block_size;
}

static int dirent_name_equals(const EXT3_DIR_T *entry, const char *name) {
    size_t len = strlen(name);
    return entry->name_len == len && memcmp(entry->name, name, len) == 0;
}

static int dirent_type(const EXT3_DIR_T *entry, const EXT3_INODE *inode) {
    if(entry->file_type == EXT3_FT_DIR ||
            (inode->i_mode & 0xf000) == EXT3_S_IFDIR)
        return FS_TYPE_DIR;
    if(entry->file_type == EXT3_FT_FILE ||
            (inode->i_mode & 0xf000) == EXT3_S_IFREG)
        return FS_TYPE_FILE;
    return FS_TYPE_UNKNOWN;
}

static void inode_to_stat(node_stat_t *stat, const EXT3_INODE *inode) {
    stat->atime = inode->i_atime;
    stat->ctime = inode->i_ctime;
    stat->mtime = inode->i_mtime;
    stat->gid = inode->i_gid;
    stat->uid = inode->i_uid;
    stat->links_count = inode->i_links_count;
    stat->mode = inode->i_mode;
    stat->size = ext3_inode_file_size(inode);
}

static void stat_to_inode(const node_stat_t *stat, EXT3_INODE *inode) {
    inode->i_atime = stat->atime;
    inode->i_ctime = stat->ctime;
    inode->i_mtime = stat->mtime;
    inode->i_gid = stat->gid;
    inode->i_uid = stat->uid;
    inode->i_links_count = stat->links_count;
    /* chmod must preserve the on-disk directory/regular-file type bits. */
    inode->i_mode = (inode->i_mode & 0xf000) | (stat->mode & 0x0fff);
    ext3_inode_set_file_size(inode, stat->size);
}

static int append_dirent(ext3_t *ext3, const EXT3_DIR_T *entry,
        fsinfo_t **infos, uint32_t *count, uint32_t *capacity) {
    EXT3_INODE inode;
    int type;
    uint32_t name_len;

    if(entry->inode == 0 || dirent_name_equals(entry, ".") ||
            dirent_name_equals(entry, ".."))
        return 0;
    if(ext3_node_by_ino(ext3, entry->inode, &inode) != 0)
        return 0;
    type = dirent_type(entry, &inode);
    if(type != FS_TYPE_DIR && type != FS_TYPE_FILE)
        return 0;

    if(*count == *capacity) {
        uint32_t new_capacity = *capacity == 0 ? 16 : *capacity * 2;
        fsinfo_t *new_infos = realloc(*infos,
                sizeof(fsinfo_t) * new_capacity);
        if(new_infos == NULL)
            return -1;
        *infos = new_infos;
        *capacity = new_capacity;
    }

    fsinfo_t *info = &(*infos)[*count];
    memset(info, 0, sizeof(*info));
    name_len = entry->name_len;
    if(name_len >= FS_NODE_NAME_MAX)
        name_len = FS_NODE_NAME_MAX - 1;
    memcpy(info->name, entry->name, name_len);
    info->name[name_len] = 0;
    info->type = type;
    info->data = entry->inode;
    inode_to_stat(&info->stat, &inode);
    (*count)++;
    return 0;
}

static fsinfo_t *list_directory(ext3_t *ext3, const EXT3_INODE *dir,
        uint32_t *count) {
    uint32_t block_size = ext3_block_size(ext3);
    uint32_t blocks = dir_block_count(ext3, dir);
    uint32_t capacity = 0;
    fsinfo_t *infos = NULL;
    char buf[EXT3_MAX_BLOCK_SIZE];

    *count = 0;
    for(uint32_t lbk = 0; lbk < blocks; lbk++) {
        int32_t read_size;
        uint32_t offset = 0;

        memset(buf, 0, sizeof(buf));
        read_size = ext3_read_block(ext3, (EXT3_INODE *)dir, buf,
                (int32_t)block_size, (off_t)(lbk * block_size));
        if(read_size <= 0)
            continue;

        while(offset + 8 <= block_size) {
            EXT3_DIR_T *entry = (EXT3_DIR_T *)(buf + offset);
            uint32_t min_rec_len;

            if(entry->name_len == 0 || entry->rec_len < 12 ||
                    offset + entry->rec_len > block_size)
                break;
            min_rec_len = 4 * ((8 + entry->name_len + 3) / 4);
            if(entry->rec_len < min_rec_len)
                break;
            if(append_dirent(ext3, entry, &infos, count, &capacity) != 0) {
                free(infos);
                *count = 0;
                return NULL;
            }
            offset += entry->rec_len;
        }
    }
    /* empty directory: non-NULL buffer with *count == 0 (NULL = failure,
     * see vdevice.h) */
    if(infos == NULL)
        infos = malloc(sizeof(fsinfo_t));
    return infos;
}

static int nvmeext3_mount(vdevice_t *dev, fsinfo_t *info, void *p) {
    (void)dev;
    ext3_t *ext3 = (ext3_t *)p;
    EXT3_INODE root;
    uint32_t count;
    fsinfo_t *kids;

    if(ext3_node_by_fname(ext3, "/", &root) != 0)
        return -1;
    info->data = 2;
    inode_to_stat(&info->stat, &root);
    kids = list_directory(ext3, &root, &count);
    if(kids == NULL && count != 0)
        return -1;

    for(uint32_t offset = 0; offset < count; offset += 64) {
        uint32_t n = count - offset;
        if(n > 64)
            n = 64;
        if(vfs_new_nodes(&kids[offset], n, info->node) != 0) {
            for(uint32_t i = 0; i < n; i++)
                vfs_new_node(&kids[offset + i], info->node, false, false);
        }
    }
    free(kids);
    info->state |= FS_STATE_KIDS_LOADED;
    return 0;
}

static int nvmeext3_create(vdevice_t *dev, int pid, fsinfo_t *parent,
        fsinfo_t *info, void *p) {
    (void)dev;
    (void)pid;
    ext3_t *ext3 = (ext3_t *)p;
    int32_t parent_ino = parent->data == 0 ? 2 : (int32_t)parent->data;
    EXT3_INODE parent_inode;
    int ino;

    if(ext3_node_by_ino(ext3, parent_ino, &parent_inode) != 0)
        return -1;
    if(FS_IS_TYPE(info->type, FS_TYPE_DIR)) {
        info->stat.size = ext3_block_size(ext3);
        ino = ext3_create_dir(ext3, parent_ino, &parent_inode, info->name,
                info->stat.uid, info->stat.gid, info->stat.mode);
    }
    else {
        info->stat.size = 0;
        ino = ext3_create_file(ext3, parent_ino, &parent_inode, info->name,
                info->stat.uid, info->stat.gid, info->stat.mode);
    }
    if(ino < 0)
        return -1;
    /* journal the new dirent + inode + bitmap updates now: a crash before
     * the next commit must not lose the just-created entry */
    if(ext3_commit(ext3) != 0)
        return -1;
    info->data = (uint32_t)ino;
    if(FS_IS_TYPE(info->type, FS_TYPE_DIR))
        info->state |= FS_STATE_KIDS_LOADED;
    return 0;
}

static int nvmeext3_open(vdevice_t *dev, int fd, int from_pid,
        fsinfo_t *info, int oflag, void *p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    if((oflag & O_TRUNC) == 0)
        return 0;

    ext3_t *ext3 = (ext3_t *)p;
    EXT3_INODE inode;
    if(info->data == 0 || ext3_node_by_ino(ext3, info->data, &inode) != 0)
        return -1;
    if(ext3_truncate(ext3, info->data, &inode) != 0)
        return -1;
    /* the truncated state (freed blocks, zeroed size) must be journaled
     * before the file is handed out again */
    if(ext3_commit(ext3) != 0)
        return -1;
    inode_to_stat(&info->stat, &inode);
    return 0;
}

static int nvmeext3_stat(vdevice_t *dev, int from_pid, fsinfo_t *info,
        node_stat_t *stat, void *p) {
    (void)dev;
    (void)from_pid;
    ext3_t *ext3 = (ext3_t *)p;
    uint32_t ino = info->data == 0 ? 2 : info->data;
    EXT3_INODE inode;

    if(ext3_node_by_ino(ext3, ino, &inode) != 0)
        return -1;
    inode_to_stat(stat, &inode);
    return 0;
}

static int nvmeext3_set(vdevice_t *dev, int from_pid, fsinfo_t *info, void *p) {
    (void)dev;
    (void)from_pid;
    ext3_t *ext3 = (ext3_t *)p;
    EXT3_INODE inode;

    if(info->data == 0 || ext3_node_by_ino(ext3, info->data, &inode) != 0)
        return -1;
    stat_to_inode(&info->stat, &inode);
    if(ext3_put_node(ext3, info->data, &inode) != 0)
        return -1;
    return ext3_commit(ext3) == 0 ? 0 : -1;
}

static int nvmeext3_get(vdevice_t *dev, int from_pid, const char *fname,
        fsinfo_t *info, void *p) {
    (void)dev;
    (void)from_pid;
    ext3_t *ext3 = (ext3_t *)p;
    EXT3_DIR_T entry;
    EXT3_INODE inode;
    uint32_t ino = ext3_ino_by_fname(ext3, fname, &entry);
    uint32_t name_len;

    if(ino == 0 || ext3_node_by_ino(ext3, ino, &inode) != 0)
        return -1;
    memset(info, 0, sizeof(*info));
    name_len = entry.name_len;
    if(name_len >= FS_NODE_NAME_MAX)
        name_len = FS_NODE_NAME_MAX - 1;
    memcpy(info->name, entry.name, name_len);
    info->name[name_len] = 0;
    info->type = dirent_type(&entry, &inode);
    info->data = ino;
    inode_to_stat(&info->stat, &inode);
    return 0;
}

static fsinfo_t *nvmeext3_kids(vdevice_t *dev, fsinfo_t *info,
        uint32_t *count, void *p) {
    (void)dev;
    *count = 0;
    if(!FS_IS_TYPE(info->type, FS_TYPE_DIR))
        return NULL;

    ext3_t *ext3 = (ext3_t *)p;
    uint32_t ino = info->data == 0 ? 2 : info->data;
    EXT3_INODE inode;
    if(ext3_node_by_ino(ext3, ino, &inode) != 0)
        return NULL;
    return list_directory(ext3, &inode, count);
}

static int nvmeext3_read(vdevice_t *dev, int fd, int from_pid,
        fsinfo_t *info, void *buf, int size, off_t offset, void *p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    ext3_t *ext3 = (ext3_t *)p;
    uint32_t ino = info->data == 0 ? 2 : info->data;
    EXT3_INODE inode;
    uint64_t fsize;

    if(size < 0 || offset < 0 || ext3_node_by_ino(ext3, ino, &inode) != 0)
        return -1;
    fsize = ext3_inode_file_size(&inode);
    if((uint64_t)offset >= fsize)
        return 0;
    if((uint64_t)size > fsize - (uint64_t)offset)
        size = (int)(fsize - (uint64_t)offset);
    return size == 0 ? 0 : ext3_read(ext3, &inode, buf, size, offset);
}

static int nvmeext3_write(vdevice_t *dev, int fd, int from_pid,
        fsinfo_t *info, const void *buf, int size, off_t offset, void *p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    ext3_t *ext3 = (ext3_t *)p;
    EXT3_INODE inode;
    int written;

    if(info->data == 0 || size < 0 || offset < 0 ||
            ext3_node_by_ino(ext3, info->data, &inode) != 0)
        return -1;
    /* ordered mode: file data reaches the device before the metadata that
     * references it. This driver is single-task and registers no
     * flush/close handler, so commit here to make the inode + indirect/
     * bitmap updates durable (the ext3 analogue of ext2 put_node-per-write). */
    written = ext3_write(ext3, &inode, buf, size, offset);
    if(written >= 0) {
        inode_to_stat(&info->stat, &inode);
        if(ext3_put_node(ext3, info->data, &inode) != 0)
            return -1;
        if(ext3_commit(ext3) != 0)
            return -1;
    }
    return written;
}

static const char *_nvme_mnt = "/";

static const char *nvme_rel_path(const char *fname) {
    const char *rel = fname;
    if(_nvme_mnt[1] != 0) {
        size_t mlen = strlen(_nvme_mnt);
        if(strncmp(fname, _nvme_mnt, mlen) == 0 &&
                (fname[mlen] == '/' || fname[mlen] == 0))
            rel = fname + mlen;
        if(rel[0] == 0)
            rel = "/";
    }
    return rel;
}

static int nvmeext3_unlink(vdevice_t *dev, fsinfo_t *info,
        const char *fname, void *p) {
    (void)dev;
    ext3_t *ext3 = (ext3_t *)p;
    const char *rel = nvme_rel_path(fname);
    int ret = FS_IS_TYPE(info->type, FS_TYPE_DIR) ?
        ext3_rmdir(ext3, rel) : ext3_unlink(ext3, rel);
    if(ret != 0)
        return -1;
    /* the removal is durable once the journal commits */
    (void)ext3_commit(ext3);
    return vfs_del_node(info->node);
}

static void nvmefsd_phys_sg_probe(void) {
    uint32_t caps = bsp_nvme_caps();
    uint32_t bs = bsp_nvme_get_block_size();
    uint32_t blocks = 4096u / bs;
    if (blocks == 0 || blocks * bs != 4096u)
        return;
    uint8_t *raw0 = (uint8_t *)dma_alloc(0x20000);
    if (raw0 == NULL) {
        slog("nvmefsd: phys/sg probe dma alloc failed\n");
        return;
    }
    ewokos_addr_t pa = dma_phy_addr((ewokos_addr_t)raw0);
    uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 4095u;
    uint8_t *raw = raw0 + bump;
    pa += bump;
    uint8_t *p1 = raw;
    ewokos_addr_t p1pa = pa;
    uint8_t *p[4] = { raw, raw + 4096, raw + 16384, raw + 20480 };
    uint8_t *c[4] = { raw + 8192, raw + 12288, raw + 24576, raw + 28672 };
    ewokos_addr_t ppa[4] = { pa, pa + 4096, pa + 16384, pa + 20480 };
    int rc1 = bsp_nvme_read(0, c[0], blocks);
    int rc2 = bsp_nvme_read(blocks, c[1], blocks);
    int rc3 = bsp_nvme_read((uint64_t)blocks * 2u, c[2], blocks);
    int rc4 = bsp_nvme_read((uint64_t)blocks * 3u, c[3], blocks);
    int pr = (caps & BSP_NVME_CAP_PHYS) ?
            bsp_nvme_read_phys(0, p1, p1pa, blocks) : -1;
    int phys_match = (pr == (int)blocks && rc1 == (int)blocks &&
            memcmp(p1, c[0], 4096) == 0);
    int sr = (caps & BSP_NVME_CAP_SG) ? bsp_nvme_read_sg((const bsp_nvme_sg_t[]) {
            { 0, ppa[0], 4096 }, { blocks, ppa[1], 4096 },
            { (uint64_t)blocks * 2u, ppa[2], 4096 },
            { (uint64_t)blocks * 3u, ppa[3], 4096 } }, 4) : -1;
    int sg_match = (sr == 16384 && rc2 == (int)blocks && rc3 == (int)blocks &&
            rc4 == (int)blocks && memcmp(p[0], c[0], 4096) == 0 &&
            memcmp(p[1], c[1], 4096) == 0 &&
            memcmp(p[2], c[2], 4096) == 0 &&
            memcmp(p[3], c[3], 4096) == 0);
    int wr = (caps & BSP_NVME_CAP_PHYS) ?
            bsp_nvme_write_phys(0, p1, p1pa, blocks) : -1;
    int wrr = wr == (int)blocks ? bsp_nvme_read(0, c[0], blocks) : -1;
    int wr_match = (wr == (int)blocks && wrr == (int)blocks &&
            memcmp(p1, c[0], 4096) == 0);
    slog("nvmefsd: phys/sg caps=%x blocks=%u phys_rc=%d match=%d "
         "sg_rc=%d sg_match=%d write_rc=%d write_match=%d\n",
         (unsigned)caps, (unsigned)blocks, pr, phys_match, sr, sg_match,
         wr, wr_match);
    dma_free(raw0);
}

static void nvmefsd_log_fs_info(const ext3_t *ext3) {
    char volume[sizeof(ext3->super.s_volume_name) + 1];
    uint32_t block_size = ext3_block_size(ext3);
    uint64_t nvme_blocks = bsp_nvme_get_block_count();
    uint32_t nvme_block_size = bsp_nvme_get_block_size();
    uint64_t total_mib =
        ((uint64_t)ext3->super.s_blocks_count * block_size) >> 20;
    uint64_t free_mib =
        ((uint64_t)ext3->super.s_free_blocks_count * block_size) >> 20;

    memcpy(volume, ext3->super.s_volume_name,
            sizeof(ext3->super.s_volume_name));
    volume[sizeof(ext3->super.s_volume_name)] = 0;
    for(int i = (int)sizeof(ext3->super.s_volume_name) - 1;
            i >= 0 && (volume[i] == 0 || volume[i] == ' '); i--)
        volume[i] = 0;

    klog("nvmefsd: NVMe blocks=%llu block_size=%u capacity=%llu MiB\n",
        (unsigned long long)nvme_blocks, nvme_block_size,
        (unsigned long long)((nvme_blocks * nvme_block_size) >> 20));
    klog("nvmefsd: %s volume='%s' block_size=%u blocks=%u free=%u "
        "capacity=%llu MiB free=%llu MiB\n",
        ext3_has_journal(ext3) ? "ext3" : "ext2",
        volume[0] != 0 ? volume : "<none>", block_size,
        ext3->super.s_blocks_count, ext3->super.s_free_blocks_count,
        (unsigned long long)total_mib, (unsigned long long)free_mib);
    klog("nvmefsd: inodes=%u free_inodes=%u groups=%d "
        "state=0x%04x revision=%u\n",
        ext3->super.s_inodes_count, ext3->super.s_free_inodes_count,
        ext3->group_num, ext3->super.s_state, ext3->super.s_rev_level);
}

static int nvmeext3_umount(vdevice_t *dev, ewokos_addr_t node, void *p) {
    (void)dev;
    (void)node;
    (void)p;
    /* Actual flush/shutdown runs in main() after device_run unwinds so a
     * slow NVMe flush never runs inside the IPC handler watchdog window. */
    return 0;
}

int main(int argc, char **argv) {
    const char *mount_point = argc > 1 ? argv[1] : "/mnt";
    ext3_t ext3;
    vdevice_t dev;
    int ret;

    if(!nvme_data_disk_allowed()) {
        klog("nvmefsd: no separate boot root; not re-claiming the root NVMe\n");
        return 0;
    }
    ret = bsp_nvme_init();
    if(ret != 0) {
        klog("nvmefsd: NVMe init failed (err=%d)\n", ret);
        return ret;
    }
    int32_t temp_mc = bsp_nvme_get_temp_mc();
    if (temp_mc >= 0)
        slog("nvmefsd: smart temp=%d.%03dC\n", temp_mc / 1000,
                (temp_mc < 0 ? -temp_mc : temp_mc) % 1000);
    else
        slog("nvmefsd: smart temp unavailable\n");
    nvmefsd_phys_sg_probe();
    ret = ext3_init_ex2(&ext3, sd_read, nvme_read_blocks, sd_write,
            nvme_write_blocks, sd_flush, NVME_FS_BUFFER_SIZE);
    if(ret != 0) {
        if(ret == EXT3_ERR_JOURNAL)
            klog("nvmefsd: ext3 journal unusable, run e2fsck! (err=%d)\n", ret);
        else
            klog("nvmefsd: no supported ext2/ext3 filesystem (err=%d)\n", ret);
        (void)bsp_nvme_shutdown();
        sd_quit();
        return ret;
    }
    nvmefsd_log_fs_info(&ext3);

    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, ext3_has_journal(&ext3) ? "nvmefs(ext3)" : "nvmefs(ext2)");
    dev.mount = nvmeext3_mount;
    dev.read = nvmeext3_read;
    dev.write = nvmeext3_write;
    dev.create = nvmeext3_create;
    dev.open = nvmeext3_open;
    dev.stat = nvmeext3_stat;
    dev.set = nvmeext3_set;
    dev.get = nvmeext3_get;
    dev.kids = nvmeext3_kids;
    dev.unlink = nvmeext3_unlink;
    dev.umount = nvmeext3_umount;
    dev.extra_data = &ext3;
    _nvme_mnt = mount_point;

    ret = device_run(&dev, mount_point, FS_TYPE_DIR, 0777, false);
    if(ret != 0)
        klog("nvmefsd: mount at %s failed (err=%d)\n", mount_point, ret);
    ext3_quit(&ext3);
    if(bsp_nvme_shutdown() != 0)
        slog("nvmefsd: clean unmount, NVMe shutdown failed\n");
    else
        slog("nvmefsd: clean unmount, NVMe shutdown complete\n");
    sd_quit();
    return ret;
}
