#include "fdt.h"

#include <kstring.h>

#define FDT_MAGIC 0xd00dfeedU
#define FDT_BEGIN_NODE 1
#define FDT_END_NODE 2
#define FDT_PROP 3
#define FDT_NOP 4
#define FDT_END 9

struct fdt_header {
    uint32_t magic;
    uint32_t totalsize;
    uint32_t off_dt_struct;
    uint32_t off_dt_strings;
    uint32_t off_mem_rsvmap;
    uint32_t version;
    uint32_t last_comp_version;
    uint32_t boot_cpuid_phys;
    uint32_t size_dt_strings;
    uint32_t size_dt_struct;
};

static uint32_t be32(const void *p) {
    const uint8_t *b = p;
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
           ((uint32_t)b[2] << 8) | b[3];
}

static uint64_t cells_u64(const uint32_t *cells) {
    return ((uint64_t)be32(cells) << 32) | be32(cells + 1);
}

static const char *path_join(char *path, size_t size, const char *name) {
    size_t len = strlen(path);
    size_t name_len = strlen(name);
    if(len == 0) {
        if(name_len + 2 > size)
            return NULL;
        path[0] = '/';
        strcpy(path + 1, name);
    } else if(len == 1 && path[0] == '/') {
        if(name_len + 2 > size)
            return NULL;
        strcpy(path + 1, name);
    } else {
        if(len + name_len + 2 > size)
            return NULL;
        path[len] = '/';
        strcpy(path + len + 1, name);
    }
    return path;
}

static void path_parent(char *path) {
    size_t len = strlen(path);
    while(len > 0 && path[len - 1] != '/')
        len--;
    if(len == 0)
        return;
    if(len == 1)
        path[1] = 0;
    else
        path[len - 1] = 0;
}

static int fdt_get_property(const void *fdt, const char *wanted_path,
                            const char *wanted_name, const void **value,
                            size_t *value_len) {
    const struct fdt_header *h = fdt;
    const uint8_t *base = fdt;
    const uint8_t *p = base + be32(&h->off_dt_struct);
    const uint8_t *end = p + be32(&h->size_dt_struct);
    const char *strings = (const char *)(base + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;

    while(p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if(token == FDT_BEGIN_NODE) {
            const char *name = (const char *)p;
            size_t len = strlen(name) + 1;
            if(p + len > end)
                return -1;
            if(depth == 0)
                strcpy(path, "/");
            else if(path_join(path, sizeof(path), name) == NULL)
                return -1;
            p += (len + 3) & ~3U;
            depth++;
        } else if(token == FDT_END_NODE) {
            if(depth == 0)
                return -1;
            depth--;
            path_parent(path);
        } else if(token == FDT_PROP) {
            uint32_t len;
            uint32_t nameoff;
            const char *name;
            const uint8_t *data;
            if(p + 8 > end)
                return -1;
            len = be32(p);
            nameoff = be32(p + 4);
            p += 8;
            if(p + len > end || nameoff >= be32(&h->size_dt_strings))
                return -1;
            name = strings + nameoff;
            data = p;
            if(depth != 0 && strcmp(path, wanted_path) == 0 &&
               strcmp(name, wanted_name) == 0) {
                *value = data;
                *value_len = len;
                return 0;
            }
            p += (len + 3) & ~3U;
        } else if(token == FDT_NOP) {
            continue;
        } else if(token == FDT_END) {
            break;
        } else {
            return -1;
        }
    }
    return -1;
}

static int fdt_get_u64(const void *fdt, const char *path, const char *name,
                       uint64_t *out) {
    const void *value;
    size_t len;
    if(fdt_get_property(fdt, path, name, &value, &len) != 0)
        return -1;
    if(len == 4) {
        *out = be32(value);
        return 0;
    }
    if(len == 8) {
        *out = cells_u64(value);
        return 0;
    }
    return -1;
}

static int fdt_get_reg(const void *fdt, const char *path, uint64_t *base,
                       uint64_t *size);

static int fdt_node_enabled(const void *fdt, const char *path) {
    const void *value;
    size_t len;
    if(fdt_get_property(fdt, path, "status", &value, &len) != 0)
        return 1;
    return len >= 4 && memcmp(value, "okay", 4) == 0;
}

static int fdt_parse_net(const void *fdt, struct k3_platform_info *info) {
    static const char * const paths[] = {
        "/soc/ethernet@cac80000",
        "/soc/ethernet@cac82000"
    };
    const void *value;
    size_t len;
    uint64_t size;
    uint64_t phases;
    k3_platform_data_t *net = &info->net;

    for(uint32_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        if(fdt_node_enabled(fdt, paths[i]) &&
           fdt_get_reg(fdt, paths[i], &net->gmac_paddr, &size) == 0) {
            net->gmac_size = (uint32_t)size;
            break;
        }
    }
    if(net->gmac_paddr == 0)
        return 0;

    net->magic = K3_PLATFORM_DATA_MAGIC;
    net->version = K3_PLATFORM_DATA_VERSION;
    net->phy_mode = K3_PHY_MODE_RGMII;
    net->phy_addr = 1;
    (void)fdt_get_reg(fdt, "/soc/system-controller@d4282800",
                      &net->apmu_paddr, &size);
    if(net->apmu_paddr == 0)
        net->apmu_paddr = 0xd4282800ULL;
    if(net->gmac_paddr == 0xcac80000ULL) {
        net->ctrl_offset = 0x3e4;
        net->dline_offset = 0x3e8;
        net->gmac_irq = 131;
    } else {
        net->ctrl_offset = 0x3ec;
        net->dline_offset = 0x3f0;
        net->gmac_irq = 133;
    }
    for(uint32_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        if(!fdt_node_enabled(fdt, paths[i]) ||
           fdt_get_reg(fdt, paths[i], &net->gmac_paddr, &size) != 0)
            continue;
        if(fdt_get_u64(fdt, paths[i], "spacemit,ctrl-offset", &phases) == 0)
            net->ctrl_offset = (uint32_t)phases;
        if(fdt_get_u64(fdt, paths[i], "spacemit,dline-offset", &phases) == 0)
            net->dline_offset = (uint32_t)phases;
        if(fdt_get_u64(fdt, paths[i], "spacemit,tx-phase", &phases) == 0)
            net->tx_phase = (uint32_t)phases;
        if(fdt_get_u64(fdt, paths[i], "spacemit,rx-phase", &phases) == 0)
            net->rx_phase = (uint32_t)phases;
        if(fdt_get_property(fdt, paths[i], "mac-address", &value, &len) == 0 &&
           len >= 6)
            memcpy(net->mac, value, 6);
        if(fdt_get_property(fdt, paths[i], "interrupts", &value, &len) == 0 &&
           len >= 4)
            net->gmac_irq = be32(value);
        break;
    }
    return 0;
}

static int fdt_get_reg(const void *fdt, const char *path, uint64_t *base,
                       uint64_t *size) {
    const void *value;
    size_t len;
    const uint32_t *cells;
    if(fdt_get_property(fdt, path, "reg", &value, &len) != 0)
        return -1;
    cells = value;
    if(len >= 16) {
        *base = cells_u64(cells);
        *size = cells_u64(cells + 2);
        return 0;
    }
    if(len >= 8) {
        *base = be32(cells);
        *size = be32(cells + 1);
        return 0;
    }
    return -1;
}

static int fdt_memory_reg(const void *fdt, uint64_t *base, uint64_t *size) {
    const struct fdt_header *h = fdt;
    const uint8_t *start = (const uint8_t *)fdt + be32(&h->off_dt_struct);
    const uint8_t *p = start;
    const uint8_t *end = p + be32(&h->size_dt_struct);
    const char *strings = (const char *)((const uint8_t *)fdt + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;

    while(p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if(token == FDT_BEGIN_NODE) {
            const char *name = (const char *)p;
            size_t len = strlen(name) + 1;
            if(p + len > end)
                return -1;
            if(depth == 0)
                strcpy(path, "/");
            else if(path_join(path, sizeof(path), name) == NULL)
                return -1;
            p += (len + 3) & ~3U;
            depth++;
        } else if(token == FDT_END_NODE) {
            if(depth == 0)
                return -1;
            depth--;
            path_parent(path);
        } else if(token == FDT_PROP) {
            uint32_t len = be32(p);
            uint32_t nameoff = be32(p + 4);
            const char *name;
            p += 8;
            if(p + len > end || nameoff >= be32(&h->size_dt_strings))
                return -1;
            name = strings + nameoff;
            if(depth != 0 && strncmp(path, "/memory@", 8) == 0 &&
               strcmp(name, "reg") == 0) {
                const uint32_t *cells = (const uint32_t *)p;
                if(len >= 16) {
                    *base = cells_u64(cells);
                    *size = cells_u64(cells + 2);
                    return 0;
                }
                if(len >= 8) {
                    *base = be32(cells);
                    *size = be32(cells + 1);
                    return 0;
                }
            }
            p += (len + 3) & ~3U;
        } else if(token == FDT_NOP) {
            continue;
        } else if(token == FDT_END) {
            break;
        } else {
            return -1;
        }
    }
    return -1;
}

static int fdt_node_enabled(const void *fdt, const char *path);

static uint32_t fdt_count_cpus(const void *fdt) {
    const struct fdt_header *h = fdt;
    const uint8_t *p = (const uint8_t *)fdt + be32(&h->off_dt_struct);
    const uint8_t *end = p + be32(&h->size_dt_struct);
    char path[256] = "";
    unsigned depth = 0;
    uint32_t count = 0;

    while(p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if(token == FDT_BEGIN_NODE) {
            const char *name = (const char *)p;
            size_t len = strlen(name) + 1;
            if(p + len > end)
                break;
            if(depth == 0)
                strcpy(path, "/");
            else if(path_join(path, sizeof(path), name) == NULL)
                break;
            p += (len + 3) & ~3U;
            depth++;
            if(strncmp(path, "/cpus/cpu@", 10) == 0 &&
               strchr(path + 10, '/') == NULL &&
               fdt_node_enabled(fdt, path))
                count++;
        } else if(token == FDT_END_NODE) {
            if(depth == 0)
                break;
            depth--;
            path_parent(path);
        } else if(token == FDT_PROP) {
            uint32_t len = be32(p);
            p += 8;
            if(p + len > end)
                break;
            p += (len + 3) & ~3U;
        } else if(token == FDT_NOP) {
            continue;
        } else if(token == FDT_END) {
            break;
        } else {
            break;
        }
    }
    return count;
}

int k3_fdt_parse(const void *fdt, struct k3_platform_info *info) {
    const struct fdt_header *h = fdt;
    const void *value = NULL;
    size_t len = 0;
    uint64_t size = 0;
    char stdout_path[128] = "";

    if(fdt == NULL || be32(&h->magic) != FDT_MAGIC)
        return -1;
    memset(info, 0, sizeof(*info));
    if(fdt_memory_reg(fdt, &info->ram_base, &info->ram_size) != 0)
        return -1;
    if(fdt_get_u64(fdt, "/cpus", "timebase-frequency",
                   &info->timebase_hz) != 0)
        return -1;
    fdt_get_u64(fdt, "/chosen", "linux,initrd-start", &info->initrd_start);
    fdt_get_u64(fdt, "/chosen", "linux,initrd-end", &info->initrd_end);
    if(fdt_get_property(fdt, "/", "model", &value, &len) == 0 && len > 0) {
        size_t copy = len < sizeof(info->model) ? len : sizeof(info->model) - 1;
        memcpy(info->model, value, copy);
        info->model[copy] = 0;
    }
    if(fdt_get_property(fdt, "/chosen", "stdout-path", &value, &len) == 0 &&
       len > 0) {
        size_t copy = len < sizeof(stdout_path) ? len : sizeof(stdout_path) - 1;
        memcpy(stdout_path, value, copy);
        stdout_path[copy] = 0;
        char *colon = strchr(stdout_path, ':');
        if(colon != NULL)
            *colon = 0;
        fdt_get_reg(fdt, stdout_path, &info->uart_paddr, &size);
    }
    if(info->uart_paddr == 0)
        info->uart_paddr = 0xd4017000ULL;
    info->enabled_harts = fdt_count_cpus(fdt);
    if(info->enabled_harts == 0)
        info->enabled_harts = 1;
    fdt_get_reg(fdt, "/soc/interrupt-controller@e0804000", &info->aplic_paddr, &info->aplic_size);
    fdt_get_reg(fdt, "/soc/interrupt-controller@e0400000", &info->imsic_paddr, &info->imsic_size);
    fdt_get_reg(fdt, "/soc/mmc@d4280000", &info->sdhci_paddr, &info->sdhci_size);
    fdt_get_u64(fdt, "/chosen", "k3,sdhci-write-test", &info->sdhci_write_test);
    fdt_get_u64(fdt, "/chosen", "k3,rootfs-sd", &info->rootfs_from_sd);
    fdt_parse_net(fdt, info);
    return 0;
}
