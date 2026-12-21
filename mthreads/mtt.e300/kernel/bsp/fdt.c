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

static uint32_t be32(const void* p) {
    const uint8_t* b = (const uint8_t*)p;
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
           ((uint32_t)b[2] << 8) | b[3];
}

static uint64_t cells_u64(const uint32_t* cells) {
    return ((uint64_t)be32(cells) << 32) | be32(cells + 1);
}

static const char* path_join(char* path, size_t size, const char* name) {
    size_t len = strlen(path);
    size_t name_len = strlen(name);
    if (len == 0) {
        if (name_len + 2 > size)
            return NULL;
        path[0] = '/';
        strcpy(path + 1, name);
    } else if (len == 1 && path[0] == '/') {
        if (name_len + 2 > size)
            return NULL;
        strcpy(path + 1, name);
    } else {
        if (len + name_len + 2 > size)
            return NULL;
        path[len] = '/';
        strcpy(path + len + 1, name);
    }
    return path;
}

static void path_parent(char* path) {
    size_t len = strlen(path);
    while (len > 0 && path[len - 1] != '/')
        len--;
    if (len == 0)
        return;
    if (len == 1)
        path[1] = 0;
    else
        path[len - 1] = 0;
}

static int fdt_get_property(const void* fdt, const char* wanted_path,
                            const char* wanted_name, const void** value,
                            size_t* value_len) {
    const struct fdt_header* h = (const struct fdt_header*)fdt;
    const uint8_t* base = (const uint8_t*)fdt;
    const uint8_t* p = base + be32(&h->off_dt_struct);
    const uint8_t* end = p + be32(&h->size_dt_struct);
    const char* strings = (const char*)(base + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;

    while (p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if (token == FDT_BEGIN_NODE) {
            const char* name = (const char*)p;
            size_t len = strlen(name) + 1;
            if (p + len > end)
                return -1;
            if (depth == 0)
                strcpy(path, "/");
            else if (path_join(path, sizeof(path), name) == NULL)
                return -1;
            p += (len + 3) & ~3U;
            depth++;
        } else if (token == FDT_END_NODE) {
            if (depth == 0)
                return -1;
            depth--;
            path_parent(path);
        } else if (token == FDT_PROP) {
            uint32_t len;
            uint32_t nameoff;
            const char* name;
            const uint8_t* data;
            if (p + 8 > end)
                return -1;
            len = be32(p);
            nameoff = be32(p + 4);
            p += 8;
            if (p + len > end || nameoff >= be32(&h->size_dt_strings))
                return -1;
            name = strings + nameoff;
            data = p;
            if (depth != 0 && strcmp(path, wanted_path) == 0 &&
                strcmp(name, wanted_name) == 0) {
                *value = data;
                *value_len = len;
                return 0;
            }
            p += (len + 3) & ~3U;
        } else if (token == FDT_NOP) {
            continue;
        } else if (token == FDT_END) {
            break;
        } else {
            return -1;
        }
    }
    return -1;
}

static int fdt_get_u64(const void* fdt, const char* path, const char* name,
                       uint64_t* out) {
    const void* value;
    size_t len;
    if (fdt_get_property(fdt, path, name, &value, &len) != 0)
        return -1;
    if (len == 4) {
        *out = be32(value);
        return 0;
    }
    if (len == 8) {
        *out = cells_u64((const uint32_t*)value);
        return 0;
    }
    return -1;
}

static int fdt_memory_reg(const void* fdt, uint64_t* base, uint64_t* size) {
    const struct fdt_header* h = (const struct fdt_header*)fdt;
    const uint8_t* p = (const uint8_t*)fdt + be32(&h->off_dt_struct);
    const uint8_t* end = p + be32(&h->size_dt_struct);
    const char* strings = (const char*)((const uint8_t*)fdt + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;

    while (p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if (token == FDT_BEGIN_NODE) {
            const char* name = (const char*)p;
            size_t len = strlen(name) + 1;
            if (p + len > end)
                return -1;
            if (depth == 0)
                strcpy(path, "/");
            else if (path_join(path, sizeof(path), name) == NULL)
                return -1;
            p += (len + 3) & ~3U;
            depth++;
        } else if (token == FDT_END_NODE) {
            if (depth == 0)
                return -1;
            depth--;
            path_parent(path);
        } else if (token == FDT_PROP) {
            uint32_t len;
            uint32_t nameoff;
            const char* name;
            if (p + 8 > end)
                return -1;
            len = be32(p);
            nameoff = be32(p + 4);
            p += 8;
            if (p + len > end || nameoff >= be32(&h->size_dt_strings))
                return -1;
            name = strings + nameoff;
            if (depth != 0 && strcmp(name, "reg") == 0 &&
                (strcmp(path, "/memory") == 0 ||
                 strncmp(path, "/memory@", 8) == 0) &&
                strchr(path + 1, '/') == NULL) {
                const uint32_t* cells = (const uint32_t*)p;
                if (len >= 16) {
                    uint64_t b = cells_u64(cells);
                    uint64_t s = cells_u64(cells + 2);
                    if (s != 0) {
                        *base = b;
                        *size = s;
                        return 0;
                    }
                } else if (len >= 8) {
                    uint64_t b = be32(cells);
                    uint64_t s = be32(cells + 1);
                    if (s != 0) {
                        *base = b;
                        *size = s;
                        return 0;
                    }
                }
            }
            p += (len + 3) & ~3U;
        } else if (token == FDT_NOP) {
            continue;
        } else if (token == FDT_END) {
            break;
        } else {
            return -1;
        }
    }
    return -1;
}

static void add_resv(struct mtt_e300_platform_info* info, uint64_t base,
                     uint64_t size) {
    if (size == 0 || base == 0 || info->resv_count >= MTT_E300_MAX_RESV)
        return;
    if (size > UINT64_MAX - base)
        return;
    info->resv[info->resv_count].base = base;
    info->resv[info->resv_count].size = size;
    info->resv_count++;
}

static void fdt_parse_reserved(const void* fdt,
                               struct mtt_e300_platform_info* info) {
    const struct fdt_header* h = (const struct fdt_header*)fdt;
    const uint8_t* base = (const uint8_t*)fdt;
    const uint8_t* p = base + be32(&h->off_dt_struct);
    const uint8_t* end = p + be32(&h->size_dt_struct);
    const char* strings = (const char*)(base + be32(&h->off_dt_strings));
    char path[256] = "";
    unsigned depth = 0;

    /* /reserved-memory child nodes (no-map carve-outs: ISP/CSI/ICC/ADSP) */
    while (p + 4 <= end) {
        uint32_t token = be32(p);
        p += 4;
        if (token == FDT_BEGIN_NODE) {
            const char* name = (const char*)p;
            size_t len = strlen(name) + 1;
            if (p + len > end)
                break;
            if (depth == 0)
                strcpy(path, "/");
            else if (path_join(path, sizeof(path), name) == NULL)
                break;
            p += (len + 3) & ~3U;
            depth++;
        } else if (token == FDT_END_NODE) {
            if (depth == 0)
                break;
            depth--;
            path_parent(path);
        } else if (token == FDT_PROP) {
            uint32_t len;
            uint32_t nameoff;
            const char* name;
            if (p + 8 > end)
                break;
            len = be32(p);
            nameoff = be32(p + 4);
            p += 8;
            if (p + len > end || nameoff >= be32(&h->size_dt_strings))
                break;
            name = strings + nameoff;
            if (depth == 3 && strcmp(name, "reg") == 0 &&
                strncmp(path, "/reserved-memory/", 17) == 0 &&
                strchr(path + 17, '/') == NULL) {
                const uint32_t* cells = (const uint32_t*)p;
                if (len >= 16)
                    add_resv(info, cells_u64(cells), cells_u64(cells + 2));
                else if (len >= 8)
                    add_resv(info, be32(cells), be32(cells + 1));
            }
            p += (len + 3) & ~3U;
        } else if (token == FDT_NOP) {
            continue;
        } else {
            break;
        }
    }

    /* /memreserve/ entries from the header memory reservation block */
    uint32_t off = be32(&h->off_mem_rsvmap);
    uint32_t total = be32(&h->totalsize);
    if (off != 0 && off + 16 <= total) {
        const uint8_t* r = base + off;
        const uint8_t* rend = base + total;
        while (r + 16 <= rend) {
            uint64_t b = cells_u64((const uint32_t*)r);
            uint64_t s = cells_u64((const uint32_t*)(r + 8));
            if (b == 0 && s == 0)
                break;
            add_resv(info, b, s);
            r += 16;
        }
    }
}

int mtt_e300_fdt_parse(const void* fdt, struct mtt_e300_platform_info* info) {
    const struct fdt_header* h = (const struct fdt_header*)fdt;
    const void* value;
    size_t len;

    if (fdt == NULL || be32(&h->magic) != FDT_MAGIC)
        return -1;
    uint32_t total = be32(&h->totalsize);
    if (total < 40 || total > MTT_E300_FDT_MAX_SIZE)
        return -1;
    memset(info, 0, sizeof(*info));

    (void)fdt_memory_reg(fdt, &info->ram_base, &info->ram_size);
    (void)fdt_get_u64(fdt, "/chosen", "linux,initrd-start", &info->initrd_start);
    (void)fdt_get_u64(fdt, "/chosen", "linux,initrd-end", &info->initrd_end);
    (void)fdt_get_u64(fdt, "/timer", "clock-frequency", &info->timebase_hz);
    if (fdt_get_property(fdt, "/", "model", &value, &len) == 0 && len > 0) {
        size_t copy = len < sizeof(info->model) ? len : sizeof(info->model) - 1;
        memcpy(info->model, value, copy);
        info->model[copy] = 0;
    }
    fdt_parse_reserved(fdt, info);
    return 0;
}
