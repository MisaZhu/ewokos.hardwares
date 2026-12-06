/*
 * espwrite - update files on the QCOM8GEN3 SD/USB/NVMe EFI System Partition (FAT32).
 *
 * The board boots BOOTAA64.EFI / KERNEL.BIN from the FAT32 ESP; the ext3
 * rootfs updater (sdupdate) cannot touch it. This tool uses the user-space
 * SDCC2 block backend by default, the existing USB owner with -u, or the
 * NVMe rootfs daemon's raw block service with -n (the disk the rootfs was
 * mounted from; sdfsd -n owns the controller, so this never brings up a
 * second NVMe driver). It locates the EFI
 * System Partition in the GPT, and uses the shared FAT32 library (the same
 * one behind usbfat32fsd) to read/write files there.
 *
 *   espwrite list
 *   espwrite get <name> <local-file>
 *   espwrite put <local-file> <name>
 *   espwrite rm <name>
 *   espwrite boot <kernel.bin> <BOOTAA64.EFI>
 *   espwrite -u /dev/usb0 list|get|put|rm|boot ...
 *   espwrite -n list|get|put|rm|boot ...
 *   espwrite -n -p 2 list|get|put|rm ...     (GPT partition 2 instead of the ESP)
 *
 * Every put is read back and compared before it reports success.  The tool
 * uses the existing usbhostd in USB mode; the SDCC2 probe in default SD mode
 * re-initialises the bus, so reboot afterwards in that mode.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <ewoksys/vfs.h>
#include <ewoksys/usbmsc.h>

#include <bsp/bsp_sd.h>
#include <sd/sd.h>
#include <fat32/fat32fs.h>

#define GPT_SIGNATURE 0x5452415020494645ULL

typedef struct {
    uint64_t signature;
    uint32_t revision;
    uint32_t size;
    uint32_t crc32;
    uint32_t reserved;
    uint64_t my_lba;
    uint64_t alternate_lba;
    uint64_t first_usable_lba;
    uint64_t last_usable_lba;
    uint8_t  disk_guid[16];
    uint64_t entry_lba;
    uint32_t entry_count;
    uint32_t entry_size;
    uint32_t entry_crc32;
} __attribute__((packed)) gpt_header_t;

typedef struct {
    uint8_t  type_guid[16];
    uint8_t  part_guid[16];
    uint64_t first_lba;
    uint64_t last_lba;
    uint64_t attrs;
    uint8_t  name[72];
} __attribute__((packed)) gpt_entry_t;

/* EFI System Partition: C12A7328-F81F-11D2-BA4B-00A0C93EC93B */
static const uint8_t _esp_type[16] = {
    0x28, 0x73, 0x2a, 0xc1, 0x1f, 0xf8, 0xd2, 0x11,
    0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b
};

static uint32_t _esp_start = 0;
static uint32_t _esp_sectors = 0;
static int _usb_pid = -1;
static int _nvme_pid = -1;
static int _nvme_force_pid = -1;
/* -p <n>: use GPT partition n (1-based, any type) instead of the first
 * partition typed as ESP.  Needed where the loader payload lives on a
 * separate FAT32 BOOT partition (e.g. tw220: p1 ESP, p2 BOOT with /q8b/). */
static uint32_t _part_index = 0;

/* Use the existing USB owner: opening the SD backend or creating another
 * xHCI owner would disturb a live USB-root system. */
static int usb_io(int write, int32_t sector, void* buf, uint32_t count) {
    uint8_t* p = buf;
    if (sector < 0 || (uint64_t)(uint32_t)sector + count > 0x80000000ULL)
        return -1;
    while (count != 0) {
        uint32_t n = count > USBMSC_MAX_SECTORS ? USBMSC_MAX_SECTORS : count;
        /* Preserve the conservative single-sector write path. */
        if (write) n = 1;
        proto_t in, out;
        PF->init(&in)->addi(&in, sector)->addi(&in, n);
        if (write) PF->add(&in, p, n * SECTOR_SIZE);
        PF->init(&out);
        int ret = dev_cntl_by_pid(_usb_pid,
                write ? USBMSC_CMD_WRITE : USBMSC_CMD_READ, &in, &out);
        if (ret == 0 && !write) {
            int32_t len = 0;
            void* data = proto_read(&out, &len);
            if (data == NULL || len != (int32_t)(n * SECTOR_SIZE)) ret = -1;
            else memcpy(p, data, len);
        }
        PF->clear(&in);
        PF->clear(&out);
        if (ret != 0) return -1;
        sector += n;
        count -= n;
        p += n * SECTOR_SIZE;
    }
    return 0;
}

/* NVMe: the rootfs daemon (sdfsd -n) is the controller owner and serves
 * raw LBAs on its "/" node.  The FAT32 library works in 512-byte sectors,
 * so the disk's LBA size must be 512 (checked once in nvme_attach). */
static int nvme_io(int write, int32_t sector, void* buf, uint32_t count) {
    uint8_t* p = buf;
    if (sector < 0)
        return -1;
    while (count != 0) {
        uint32_t n = count > SDFSD_BLK_MAX_LBAS ? SDFSD_BLK_MAX_LBAS : count;
        proto_t in, out;
        PF->init(&in)->addi64(&in, (int64_t)sector)->addi(&in, n);
        if (write) PF->add(&in, p, n * SECTOR_SIZE);
        PF->init(&out);
        int ret = dev_cntl_by_pid(_nvme_pid,
                write ? SDFSD_CMD_BLK_WRITE : SDFSD_CMD_BLK_READ, &in, &out);
        if (ret == 0 && !write) {
            int32_t len = 0;
            void* data = proto_read(&out, &len);
            if (data == NULL || len != (int32_t)(n * SECTOR_SIZE)) ret = -1;
            else memcpy(p, data, len);
        }
        PF->clear(&in);
        PF->clear(&out);
        if (ret != 0) return -1;
        sector += n;
        count -= n;
        p += n * SECTOR_SIZE;
    }
    return 0;
}

static int nvme_attach(void) {
    fsinfo_t info;
    proto_t in, out;
    int ret = -1;
    int probe_pid = _nvme_force_pid;

    if (probe_pid < 0) {
        if (vfs_get_by_name("/", &info) != 0 || info.mount_pid < 0) {
            printf("espwrite: rootfs daemon not found\n");
            return -1;
        }
        probe_pid = info.mount_pid;
    }
    PF->init(&in);
    PF->init(&out);
    if (dev_cntl_by_pid(probe_pid, SDFSD_CMD_BLK_INFO, &in, &out) == 0) {
        int32_t lba_size = proto_read_int(&out);
        int64_t lbas = proto_read_int64(&out);
        int64_t pstart = proto_read_int64(&out);
        int64_t pend = proto_read_int64(&out);
        if (lba_size == SECTOR_SIZE && lbas > 0) {
            printf("espwrite: nvme disk lbas=%lld rootfs lba=%lld..%lld\n",
                    (long long)lbas, (long long)pstart, (long long)pend);
            _nvme_pid = probe_pid;
            ret = 0;
        } else {
            printf("espwrite: nvme lba_size %d unsupported\n", lba_size);
        }
    } else {
        printf("espwrite: rootfs daemon has no raw block service "
               "(not sdfsd -n, or an old sdfsd)\n");
    }
    PF->clear(&in);
    PF->clear(&out);
    return ret;
}

static int raw_read(int32_t sector, void* buf, uint32_t count) {
    if (_nvme_pid >= 0) return nvme_io(0, sector, buf, count);
    if (_usb_pid >= 0) return usb_io(0, sector, buf, count);
    return sd_read_sectors(sector, buf, count) ==
            (int32_t)(count * SECTOR_SIZE) ? 0 : -1;
}

static int raw_write(int32_t sector, const void* buf, uint32_t count) {
    if (_nvme_pid >= 0) return nvme_io(1, sector, (void*)buf, count);
    if (_usb_pid >= 0) return usb_io(1, sector, (void*)buf, count);
    return sd_write_sectors(sector, buf, count) ==
            (int32_t)(count * SECTOR_SIZE) ? 0 : -1;
}

static int fat_read_sector(int32_t sector, void* buf) {
    if (sector < 0 || (uint32_t)sector >= _esp_sectors)
        return -1;
    return raw_read((int32_t)_esp_start + sector, buf, 1);
}

static int fat_read_sectors(int32_t sector, void* buf, uint32_t count) {
    if (sector < 0 || (uint64_t)(uint32_t)sector + count > _esp_sectors)
        return -1;
    return raw_read((int32_t)_esp_start + sector, buf, count);
}

static int fat_write_sector(int32_t sector, const void* buf) {
    if (sector < 0 || (uint32_t)sector >= _esp_sectors)
        return -1;
    return raw_write((int32_t)_esp_start + sector, buf, 1);
}

static int find_esp(void) {
    uint8_t* sector = (uint8_t*)malloc(SECTOR_SIZE);
    gpt_header_t* hdr;
    uint8_t* entries = NULL;
    uint32_t table_bytes;
    int found = -1;

    if (sector == NULL)
        return -1;
    if (raw_read(1, sector, 1) != 0) {
        printf("espwrite: GPT header read failed\n");
        free(sector);
        return -1;
    }
    hdr = (gpt_header_t*)sector;
    if (hdr->signature != GPT_SIGNATURE || hdr->entry_size < sizeof(gpt_entry_t) ||
            hdr->entry_count == 0 || hdr->entry_lba > 0x7fffffffULL) {
        printf("espwrite: no valid GPT header\n");
        free(sector);
        return -1;
    }
    uint64_t entry_bytes = (uint64_t)hdr->entry_count * hdr->entry_size;
    if (entry_bytes > 512U * 1024U) {
        printf("espwrite: GPT table too large\n");
        free(sector);
        return -1;
    }
    table_bytes = (uint32_t)entry_bytes;
    uint32_t table_sectors = (table_bytes + SECTOR_SIZE - 1) / SECTOR_SIZE;
    entries = (uint8_t*)malloc(table_sectors * SECTOR_SIZE);
    if (entries == NULL) {
        free(sector);
        return -1;
    }
    if (raw_read((int32_t)hdr->entry_lba, entries,
                table_sectors) != 0) {
        printf("espwrite: GPT table read failed\n");
        free(entries);
        free(sector);
        return -1;
    }

    static const uint8_t zero_guid[16] = { 0 };
    for (uint32_t i = 0; i < hdr->entry_count; i++) {
        gpt_entry_t* e = (gpt_entry_t*)(entries + i * hdr->entry_size);
        int hit;
        if (_part_index != 0)
            hit = (i + 1 == _part_index) &&
                    memcmp(e->type_guid, zero_guid, sizeof(zero_guid)) != 0;
        else
            hit = memcmp(e->type_guid, _esp_type, sizeof(_esp_type)) == 0;
        if (hit) {
            if (e->first_lba > e->last_lba || e->last_lba > 0x7fffffffULL)
                break;
            _esp_start = (uint32_t)e->first_lba;
            _esp_sectors = (uint32_t)(e->last_lba - e->first_lba + 1);
            printf("espwrite: %s partition %u lba=%u..%llu (%u MiB)\n",
                    _part_index != 0 ? "GPT" : "ESP", i + 1, _esp_start,
                    (unsigned long long)e->last_lba, _esp_sectors / 2048U);
            found = 0;
            break;
        }
    }
    if (found != 0) {
        if (_part_index != 0)
            printf("espwrite: GPT partition %u not found or empty\n", _part_index);
        else
            printf("espwrite: EFI System Partition not found\n");
    }
    free(entries);
    free(sector);
    return found;
}

static int fat_open(fat32_t* fat) {
    if (fat32_init_ex(fat, fat_read_sector, fat_read_sectors,
                fat_write_sector) != 0) {
        printf("espwrite: FAT32 init failed\n");
        return -1;
    }
    return 0;
}

/* Split "EFI/BOOT/X" into its parent directory path and leaf name. */
static int split_path(const char* path, char* dir, char* leaf) {
    const char* slash = strrchr(path, '/');
    if (slash == NULL) {
        dir[0] = 0;
        strncpy(leaf, path, FAT32_NAME_MAX - 1);
        leaf[FAT32_NAME_MAX - 1] = 0;
        return 0;
    }
    size_t n = (size_t)(slash - path);
    if (n >= 200)
        return -1;
    memcpy(dir, path, n);
    dir[n] = 0;
    if (dir[0] == 0)
        strcpy(dir, "/");
    strncpy(leaf, slash + 1, FAT32_NAME_MAX - 1);
    leaf[FAT32_NAME_MAX - 1] = 0;
    return leaf[0] ? 0 : -1;
}

static int parent_dir(fat32_t* fat, const char* dir, fat32_node_t* out) {
    if (dir == NULL || dir[0] == 0 || strcmp(dir, "/") == 0) {
        fat32_root_node(fat, out);
        return 0;
    }
    if (fat32_node_by_fname(fat, dir, out) != 0 ||
            (out->attr & FAT32_ATTR_DIRECTORY) == 0) {
        printf("espwrite: directory not found: %s\n", dir);
        return -1;
    }
    return 0;
}

static char* read_local(const char* path, size_t* out_size) {
    struct stat st;
    int fd;
    char* p;
    size_t done = 0;

    if (stat(path, &st) != 0 || st.st_size <= 0) {
        printf("espwrite: cannot stat %s\n", path);
        return NULL;
    }
    fd = open(path, O_RDONLY);
    if (fd < 0) {
        printf("espwrite: cannot open %s\n", path);
        return NULL;
    }
    p = (char*)malloc((size_t)st.st_size);
    if (p == NULL) {
        close(fd);
        return NULL;
    }
    while (done < (size_t)st.st_size) {
        ssize_t n = read(fd, p + done, (size_t)st.st_size - done);
        if (n <= 0) {
            free(p);
            close(fd);
            return NULL;
        }
        done += (size_t)n;
    }
    close(fd);
    *out_size = done;
    return p;
}

static int write_file(const char* path, const char* data, size_t size) {
    fat32_t fat;
    fat32_node_t parent, node;
    char dir[256], leaf[FAT32_NAME_MAX];
    int created = 0;
    int ret = -1;

    if (fat_open(&fat) != 0)
        return -1;
    if (split_path(path, dir, leaf) != 0 ||
            parent_dir(&fat, dir, &parent) != 0)
        goto out;

    if (fat32_node_by_fname(&fat, path, &node) == 0) {
        if (node.attr & FAT32_ATTR_DIRECTORY) {
            printf("espwrite: %s is a directory\n", path);
            goto out;
        }
        if (fat32_truncate(&fat, &node) != 0) {
            printf("espwrite: truncate %s failed\n", path);
            goto out;
        }
    } else {
        if (fat32_create_file(&fat, &parent, leaf, &node) != 0) {
            printf("espwrite: create %s failed\n", path);
            goto out;
        }
        created = 1;
    }

    if (fat32_write(&fat, &node, data, (int32_t)size, 0) != (int32_t)size) {
        printf("espwrite: write %s failed\n", path);
        goto out;
    }
    node.size = (uint32_t)size;
    if (fat32_update_node(&fat, &node) != 0) {
        printf("espwrite: metadata update %s failed\n", path);
        goto out;
    }
    if (fat32_flush(&fat) != 0) {
        printf("espwrite: flush failed\n");
        goto out;
    }
    printf("espwrite: wrote %s (%u bytes%s)\n", path, (unsigned)size,
            created ? ", new" : "");
    ret = 0;

out:
    fat32_quit(&fat);
    return ret;
}

/* Fresh mount + full byte compare. */
static int verify_file(const char* path, const char* data, size_t size) {
    fat32_t fat;
    fat32_node_t node;
    char* buf;
    int ret = -1;

    if (fat_open(&fat) != 0)
        return -1;
    if (fat32_node_by_fname(&fat, path, &node) != 0) {
        printf("espwrite: verify: %s missing\n", path);
        goto out;
    }
    if (node.size != (uint32_t)size) {
        printf("espwrite: verify: %s size %u != %u\n", path, node.size,
                (unsigned)size);
        goto out;
    }
    buf = (char*)malloc(size ? size : 1);
    if (buf == NULL)
        goto out;
    if (fat32_read(&fat, &node, buf, (int32_t)size, 0) != (int32_t)size) {
        printf("espwrite: verify: read %s failed\n", path);
        free(buf);
        goto out;
    }
    if (memcmp(buf, data, size) != 0) {
        printf("espwrite: verify: %s content mismatch\n", path);
        free(buf);
        goto out;
    }
    free(buf);
    printf("espwrite: verified %s\n", path);
    ret = 0;
out:
    fat32_quit(&fat);
    return ret;
}

static int put_file(const char* local, const char* name) {
    size_t size = 0;
    char* data = read_local(local, &size);
    int ret;

    if (data == NULL)
        return -1;
    printf("espwrite: %s -> %s (%u bytes)\n", local, name, (unsigned)size);
    ret = write_file(name, data, size);
    if (ret == 0)
        ret = verify_file(name, data, size);
    free(data);
    return ret;
}

static int get_file(const char* name, const char* local) {
    fat32_t fat;
    fat32_node_t node;
    char* buf;
    int fd;
    int ret = -1;

    if (fat_open(&fat) != 0)
        return -1;
    if (fat32_node_by_fname(&fat, name, &node) != 0 ||
            (node.attr & FAT32_ATTR_DIRECTORY)) {
        printf("espwrite: %s not found\n", name);
        fat32_quit(&fat);
        return -1;
    }
    buf = (char*)malloc(node.size ? node.size : 1);
    if (buf == NULL) {
        fat32_quit(&fat);
        return -1;
    }
    if (fat32_read(&fat, &node, buf, (int32_t)node.size, 0) !=
            (int32_t)node.size) {
        printf("espwrite: read %s failed\n", name);
        free(buf);
        fat32_quit(&fat);
        return -1;
    }
    fd = open(local, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        size_t done = 0;
        while (done < node.size) {
            ssize_t n = write(fd, buf + done, node.size - done);
            if (n <= 0)
                break;
            done += (size_t)n;
        }
        close(fd);
        if (done == node.size) {
            printf("espwrite: extracted %s (%u bytes) -> %s\n", name,
                    node.size, local);
            ret = 0;
        }
    }
    free(buf);
    fat32_quit(&fat);
    return ret;
}

static void list_dir(fat32_t* fat, fat32_node_t* dir, const char* prefix) {
    fat32_dir_t it;
    fat32_node_t kid;
    if (fat32_diropen(fat, dir, &it) != 0)
        return;
    while (fat32_dirnext(fat, &it, &kid) == 1) {
        printf("espwrite:   %s%s%s%u\n", prefix, kid.name,
                (kid.attr & FAT32_ATTR_DIRECTORY) ? "/ " : " ",
                (kid.attr & FAT32_ATTR_DIRECTORY) ? 0 : kid.size);
        if ((kid.attr & FAT32_ATTR_DIRECTORY) && strcmp(kid.name, ".") != 0 &&
                strcmp(kid.name, "..") != 0) {
            char sub[512];
            snprintf(sub, sizeof(sub), "%s%s/", prefix, kid.name);
            list_dir(fat, &kid, sub);
        }
    }
    fat32_dirclose(&it);
}

static int rm_file(const char* name) {
    fat32_t fat;
    int ret;

    if (fat_open(&fat) != 0)
        return -1;
    ret = fat32_unlink(&fat, name) == 0 ? 0 : -1;
    if (ret == 0)
        ret = fat32_flush(&fat) == 0 ? 0 : -1;
    if (ret != 0)
        printf("espwrite: unlink %s failed\n", name);
    else
        printf("espwrite: removed %s\n", name);
    fat32_quit(&fat);
    return ret;
}

int main(int argc, char** argv) {
    fat32_t fat;
    int ret = 1;

    setbuf(stdout, NULL);
    if (argc >= 3 && strcmp(argv[1], "-u") == 0) {
        fsinfo_t info;
        if (vfs_get_by_name(argv[2], &info) != 0 || info.mount_pid < 0) {
            printf("espwrite: USB device not found\n");
            return 1;
        }
        _usb_pid = info.mount_pid;
        argc -= 2;
        argv += 2;
    } else if (argc >= 2 && strcmp(argv[1], "-n") == 0) {
        if (nvme_attach() != 0)
            return 1;
        argc -= 1;
        argv += 1;
    } else if (argc >= 3 && strcmp(argv[1], "-N") == 0) {
        /* Force the NVMe owner pid: a bootfs "/" mount can shadow the real
         * rootfs daemon in vfs_get_by_name, so -n would probe the wrong
         * sdfsd.  -N <pid> targets the controller owner directly. */
        _nvme_force_pid = atoi(argv[2]);
        if (nvme_attach() != 0)
            return 1;
        argc -= 2;
        argv += 2;
    }
    if (argc >= 3 && strcmp(argv[1], "-p") == 0) {
        _part_index = (uint32_t)atoi(argv[2]);
        if (_part_index == 0 || _part_index > 128) {
            printf("espwrite: bad partition index %s\n", argv[2]);
            return 1;
        }
        argc -= 2;
        argv += 2;
    }
    if (argc < 2) {
        printf("usage: espwrite [-u /dev/usb0 | -n] [-p <part>] "
               "list|get|put|rm|boot ...\n");
        return 1;
    }
    if (_usb_pid < 0 && _nvme_pid < 0 && bsp_sd_init_physical() != 0) {
        printf("espwrite: user-space SD init failed\n");
        return 1;
    }
    if (find_esp() != 0) {
        sd_quit();
        return 1;
    }

    if (strcmp(argv[1], "list") == 0) {
        if (fat_open(&fat) != 0) {
            sd_quit();
            return 1;
        }
        printf("espwrite: root listing\n");
        fat32_node_t root;
        fat32_root_node(&fat, &root);
        list_dir(&fat, &root, "");
        fat32_quit(&fat);
        ret = 0;
    } else if (strcmp(argv[1], "get") == 0 && argc >= 4) {
        ret = get_file(argv[2], argv[3]);
    } else if (strcmp(argv[1], "put") == 0 && argc >= 4) {
        ret = put_file(argv[2], argv[3]);
    } else if (strcmp(argv[1], "rm") == 0 && argc >= 3) {
        ret = rm_file(argv[2]);
    } else if (strcmp(argv[1], "boot") == 0 && argc >= 4) {
        ret = put_file(argv[2], "KERNEL.BIN");
        if (ret == 0)
            ret = put_file(argv[3], "EFI/BOOT/BOOTAA64.EFI");
    } else {
        printf("usage: espwrite [-u /dev/usb0 | -n] [-p <part>] "
               "list|get|put|rm|boot ...\n");
    }
    sd_quit();
    return ret ? 1 : 0;
}
