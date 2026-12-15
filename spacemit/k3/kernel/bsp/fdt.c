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
    return len >= 4 && memcmp((void *)value, "okay", 4) == 0;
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

static int fdt_compat_has_tcm(const char *val, size_t len) {
    size_t i = 0;
    while(i < len) {
        const char *s = val + i;
        size_t slen = 0;
        while(i + slen < len && val[i + slen] != 0)
            slen++;
        if(strstr(s, "spacemit,tcm") != NULL ||
           strstr(s, "spacemit,k3-tcm") != NULL ||
           strstr(s, "spacemit,k1-tcm") != NULL)
            return 1;
        i += slen + 1;
    }
    return 0;
}

static int fdt_node_is_tcm_name(const char *path) {
    const char *base = path;
    for(const char *p = path; *p != 0; p++) {
        if(*p == '/')
            base = p + 1;
    }
    return strncmp(base, "tcm@", 4) == 0 ||
           strncmp(base, "ai-tcm@", 7) == 0 ||
           strncmp(base, "a100-tcm@", 9) == 0;
}

static void fdt_parse_tcm(const void *fdt, struct k3_platform_info *info) {
    const struct fdt_header *h = fdt;
    const uint8_t *p = (const uint8_t *)fdt + be32(&h->off_dt_struct);
    const uint8_t *end = p + be32(&h->size_dt_struct);
    const char *strings = (const char *)((const uint8_t *)fdt + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;
    char cur_match_path[256] = "";
    int cur_is_tcm = 0;
    int cur_disabled = 0;
    uint64_t cur_base = 0;
    uint64_t cur_size = 0;
    uint64_t cur_blk = 0;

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
            cur_is_tcm = fdt_node_is_tcm_name(path);
            cur_disabled = 0;
            cur_base = 0;
            cur_size = 0;
            cur_blk = 0;
            if(cur_is_tcm)
                strcpy(cur_match_path, path);
            else
                cur_match_path[0] = 0;
        } else if(token == FDT_END_NODE) {
            if(depth == 0)
                break;
            if(cur_is_tcm && !cur_disabled && cur_base != 0 &&
               cur_size >= (128ULL * 1024ULL) &&
               cur_size <= (64ULL * 1024ULL * 1024ULL)) {
                info->tcm_paddr = cur_base;
                info->tcm_size = cur_size;
                if(cur_blk != 0 && cur_blk <= cur_size) {
                    info->tcm_block_size = (uint32_t)cur_blk;
                } else if(cur_size >= (8ULL * 384ULL * 1024ULL) &&
                          (cur_size % (384ULL * 1024ULL)) == 0) {
                    info->tcm_block_size = 384U * 1024U;
                } else if((cur_size % 8ULL) == 0) {
                    info->tcm_block_size = (uint32_t)(cur_size / 8ULL);
                } else {
                    info->tcm_block_size = (uint32_t)cur_size;
                }
                break;
            }
            cur_is_tcm = 0;
            depth--;
            path_parent(path);
        } else if(token == FDT_PROP) {
            uint32_t len = be32(p);
            uint32_t nameoff = be32(p + 4);
            const char *name;
            const uint8_t *data;
            if(p + 8 > end)
                break;
            p += 8;
            if(p + len > end || nameoff >= be32(&h->size_dt_strings))
                break;
            name = strings + nameoff;
            data = p;
            if(depth != 0) {
                if(strcmp(name, "compatible") == 0 &&
                   fdt_compat_has_tcm((const char *)data, len)) {
                    cur_is_tcm = 1;
                    strcpy(cur_match_path, path);
                } else if(strcmp(name, "status") == 0) {
                    if(len < 4 || memcmp((void *)data, (void *)"okay", 4) != 0)
                        cur_disabled = 1;
                } else if(strcmp(name, "reg") == 0) {
                    const uint32_t *cells = (const uint32_t *)data;
                    if(len >= 16) {
                        uint64_t b0 = cells_u64(cells);
                        uint64_t s0 = cells_u64(cells + 2);
                        uint64_t tot = s0;
                        uint32_t nent = len / 16;
                        for(uint32_t ei = 1; ei < nent; ei++) {
                            uint64_t bi = cells_u64(cells + ei * 4);
                            uint64_t si = cells_u64(cells + ei * 4 + 2);
                            if(bi == b0 + tot)
                                tot += si;
                            else
                                break;
                        }
                        cur_base = b0;
                        cur_size = tot;
                        if(nent > 1 && s0 > 0 && cur_blk == 0)
                            cur_blk = s0;
                    } else if(len >= 8) {
                        cur_base = be32(cells);
                        cur_size = be32(cells + 1);
                    }
                } else if(strcmp(name, "block-size") == 0 ||
                          strcmp(name, "tcm,block-size") == 0 ||
                          strcmp(name, "spacemit,block-size") == 0) {
                    if(len == 4)
                        cur_blk = be32(data);
                    else if(len == 8)
                        cur_blk = cells_u64((const uint32_t *)data);
                }
            }
            p += (len + 3) & ~3U;
        } else if(token == FDT_NOP) {
            continue;
        } else {
            break;
        }
    }
    (void)cur_match_path;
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
    fdt_get_u64(fdt, "/chosen", "k3,rootfs-sd", &info->rootfs_from_sd);
    fdt_parse_net(fdt, info);
    fdt_parse_tcm(fdt, info);
    if(info->tcm_paddr != 0 && info->tcm_size != 0) {
        if(info->net.magic != K3_PLATFORM_DATA_MAGIC) {
            info->net.magic = K3_PLATFORM_DATA_MAGIC;
            info->net.version = K3_PLATFORM_DATA_VERSION;
        }
        info->net.tcm_paddr = info->tcm_paddr;
        info->net.tcm_size = (uint32_t)info->tcm_size;
        info->net.tcm_block_size = info->tcm_block_size;
    }
    return 0;
}
