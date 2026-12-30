/* SPDX-License-Identifier: MIT */
/* Minimal hard-coded Apple M4 MacBook Pro (J604) ADT view for the user-space
 * display driver.  Shared T8132 node bases follow the J604/T8132 layout; the
 * runtime device tree from m1n1 overrides firmware reserved-memory maps and
 * root compatible while present.
 */
#include "adt.h"
#include "firmware.h"
#include "soc.h"
#include "m4_plat.h"
#include "utils.h"
#include <stdio.h>
#include <apple_m4_platform.h>

void* adt = (void*)1;
struct firmware_version os_firmware = { .version = V13_5 };
u32 chip_id = T8132;
int is_mac = 1;

#define N_DCP        1
#define N_DCP_NUB    2
#define N_DART_DCP   3
#define N_MAPPER_DCP 4
#define N_DART_DISP0 5
#define N_MAPPER_DISP0 6
#define N_DPTX_PHY   7
#define N_DP2HDMI    8
#define N_SMC        9
#define N_VRAM       10
#define N_DCPEXT0    11
#define N_DCPEXT0_NUB 12
#define N_DART_DCPEXT0 13
#define N_MAPPER_DCPEXT0 14
#define N_DART_DISPEXT0 15
#define N_MAPPER_DISPEXT0 16
#define N_ATCPHY3    17
#define N_ATCPHY0    32
#define N_ATCPHY2    33
#define N_ANS        18
#define N_AOP        19
#define N_AOP_NUB    20
#define N_DART_AOP   21
#define N_MAPPER_AOP 22
#define N_DCPEXT1    23
#define N_DCPEXT1_NUB 24
#define N_DART_DCPEXT1 25
#define N_MAPPER_DCPEXT1 26
#define N_DART_DISPEXT1 27
#define N_MAPPER_DISPEXT1 28
#define N_ATCPHY1    29
#define N_MTP        30
#define N_MTP_NUB    31

static int path_to_node(const char* path) {
    if (!path)
        return -1;
    if (!strcmp(path, "/arm-io/dcp"))
        return N_DCP;
    if (!strcmp(path, "/arm-io/dart-dcp"))
        return N_DART_DCP;
    if (!strcmp(path, "/arm-io/dart-disp0"))
        return N_DART_DISP0;
    if (!strcmp(path, "/arm-io/dcpext0"))
        return N_DCPEXT0;
    if (!strcmp(path, "/arm-io/dart-dcpext0"))
        return N_DART_DCPEXT0;
    if (!strcmp(path, "/arm-io/dart-dispext0"))
        return N_DART_DISPEXT0;
    if (!strcmp(path, "/arm-io/atc-phy0") || !strcmp(path, "/arm-io/atcphy0"))
        return N_ATCPHY0;
    if (!strcmp(path, "/arm-io/atc-phy1") || !strcmp(path, "/arm-io/atcphy1"))
        return N_ATCPHY1;
    if (!strcmp(path, "/arm-io/atc-phy2") || !strcmp(path, "/arm-io/atcphy2"))
        return N_ATCPHY2;
    if (!strcmp(path, "/arm-io/atc-phy3") || !strcmp(path, "/arm-io/atcphy3"))
        return N_ATCPHY3;
    if (!strcmp(path, "/arm-io/dcpext1"))
        return N_DCPEXT1;
    if (!strcmp(path, "/arm-io/dart-dcpext1"))
        return N_DART_DCPEXT1;
    if (!strcmp(path, "/arm-io/dart-dispext1"))
        return N_DART_DISPEXT1;
    if (!strcmp(path, "/arm-io/dptx-phy") || !strcmp(path, "/arm-io/lpdptx-phy0"))
        return N_DPTX_PHY;
    if (!strcmp(path, "/arm-io/dp2hdmi-gpio0") || !strcmp(path, "/arm-io/dp2hdmi-gpio"))
        return N_DP2HDMI;
    if (!strcmp(path, "/arm-io/smc"))
        return N_SMC;
    if (!strcmp(path, "/arm-io/ans"))
        return N_ANS;
    if (!strcmp(path, "/arm-io/aop"))
        return N_AOP;
    if (!strcmp(path, "/arm-io/dart-aop"))
        return N_DART_AOP;
    if (!strcmp(path, "/arm-io/mtp"))
        return N_MTP;
    if (!strcmp(path, "/vram"))
        return N_VRAM;
    if (!strcmp(path, "/product"))
        return 100;
    if (!strcmp(path, "/arm-io"))
        return 101;
    return -1;
}

int adt_path_offset(const void* a, const char* path) {
    (void)a;
    return path_to_node(path);
}

int adt_path_offset_trace(const void* a, const char* path, int* offsets) {
    (void)a;
    int n = path_to_node(path);
    if (offsets) {
        offsets[0] = n;
        if (n >= 0)
            offsets[1] = 0;
    }
    return n;
}

int adt_first_child_offset(const void* a, int nodeoffset) {
    (void)a;
    switch (nodeoffset) {
        case N_DCP: return N_DCP_NUB;
        case N_DART_DCP: return N_MAPPER_DCP;
        case N_DART_DISP0: return N_MAPPER_DISP0;
        case N_DCPEXT0: return N_DCPEXT0_NUB;
        case N_AOP: return N_AOP_NUB;
        case N_DART_AOP: return N_MAPPER_AOP;
        case N_DART_DCPEXT0: return N_MAPPER_DCPEXT0;
        case N_DART_DISPEXT0: return N_MAPPER_DISPEXT0;
        case N_DCPEXT1: return N_DCPEXT1_NUB;
        case N_DART_DCPEXT1: return N_MAPPER_DCPEXT1;
        case N_DART_DISPEXT1: return N_MAPPER_DISPEXT1;
        case N_MTP: return N_MTP_NUB;
        default: return -1;
    }
}

static const struct adt_segment_ranges aop_segments[] = {
    { 0x390c00000ULL, 0x1000000ULL, 0x390c00000ULL, 0x99000u, 3 },
    { 0x390c99000ULL, 0x1099000ULL, 0x390c99000ULL, 0xef000u, 2 },
    { 0x10000ab0000ULL, 0x1188000ULL, 0x10000000000ULL, 0x7000u, 1 },
    { 0x10003f78000ULL, 0xfd000000ULL, 0x10003f78000ULL, 0x27000u, 0xa },
};

static const struct adt_segment_ranges dcpext1_segments[] = {
    { 0x100002a8000ULL, 0x0ULL, 0x10001c4c000ULL, 0x806000, 1 },
    { 0x103e3944000ULL, 0x806000ULL, 0x10002454000ULL, 0x325000, 0 },
    { 0x10003f54000ULL, 0xb2b000ULL, 0x10003f54000ULL, 0x24000, 0xa },
    { 0x103e2944000ULL, 0xffffffffffffffffULL, 0x1000277c000ULL, 0x1000000, 2 },
};

static const struct adt_segment_ranges dcpext0_segments[] = {
    { 0x100002a8000ULL, 0x0ULL, 0x10001c4c000ULL, 0x806000, 1 },
    { 0x103e4c6c000ULL, 0x806000ULL, 0x10002454000ULL, 0x325000, 0 },
    { 0x10003f30000ULL, 0xb2b000ULL, 0x10003f30000ULL, 0x24000, 0xa },
    { 0x103e3c6c000ULL, 0xffffffffffffffffULL, 0x1000277c000ULL, 0x1000000, 2 },
};

static const struct adt_segment_ranges dcp_segments[] = {
    { 0x100002a8000ULL, 0x0ULL, 0x10001c4c000ULL, 0x806000, 1 },
    { 0x103e4f94000ULL, 0x806000ULL, 0x10002454000ULL, 0x325000, 0 },
    { 0x10003f0c000ULL, 0xb2b000ULL, 0x10003f0c000ULL, 0x24000, 0xa },
    { 0x103e5c1c000ULL, 0xffffffffffffffffULL, 0x10000b70000ULL, 0x1000000, 2 },
    { 0x103e5c18000ULL, 0xffffffffffffffffULL, 0x10001b88000ULL, 0x4000, 2 },
    { 0x103e5b58000ULL, 0xffffffffffffffffULL, 0x10001b8c000ULL, 0xc0000, 2 },
};

struct dt_prop {
    const char* name;
    const u8* data;
    u32 len;
};

struct dt_node {
    const char* name;
    char path[160];
    struct dt_prop props[32];
    int nprops;
};

typedef int (*dt_node_fn)(const struct dt_node* node, void* cookie);

static u32 fdt_be32(const u8* p) {
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3];
}

static u64 fdt_be64(const u8* p) {
    return ((u64)fdt_be32(p) << 32) | fdt_be32(p + 4);
}

static const u8* dt_blob;
static u32 dt_total;
static u32 dt_struct_off;
static u32 dt_strings_off;
static u32 dt_strings_size;
static int dt_ready = -1;

static int dt_open(void) {
    if (dt_ready >= 0)
        return dt_ready;
    dt_ready = -1;
    apple_m4_bootinfo_t* bi = (apple_m4_bootinfo_t*)m4_map_ram_nc(
            APPLE_M4_BOOTINFO_PHYS, sizeof(apple_m4_bootinfo_t));
    if (!bi || bi->magic != APPLE_M4_BOOTINFO_MAGIC || !bi->dtb_addr ||
            bi->dtb_size < 40)
        return dt_ready;
    const u8* fdt = (const u8*)m4_map_ram_nc(bi->dtb_addr, (u32)bi->dtb_size);
    if (!fdt || fdt_be32(fdt) != 0xd00dfeedu)
        return dt_ready;
    u32 total = fdt_be32(fdt + 4);
    u32 off_struct = fdt_be32(fdt + 8);
    u32 off_strings = fdt_be32(fdt + 12);
    u32 size_strings = fdt_be32(fdt + 32);
    if (total > bi->dtb_size || total < 40 || off_struct >= total ||
            size_strings > total || off_strings > total - size_strings)
        return dt_ready;
    dt_blob = fdt;
    dt_total = total;
    dt_struct_off = off_struct;
    dt_strings_off = off_strings;
    dt_strings_size = size_strings;
    dt_ready = 0;
    return dt_ready;
}

static const struct dt_prop* dt_prop_get(const struct dt_node* node, const char* name) {
    for (int i = 0; i < node->nprops; i++)
        if (!strcmp(node->props[i].name, name))
            return &node->props[i];
    return NULL;
}

static int dt_walk_node(const u8** pp, const u8* end, const char* parent,
        int depth, dt_node_fn fn, void* cookie) {
    const u8* p = *pp;
    if (p + 4 > end || fdt_be32(p) != 1)
        return 0;
    p += 4;
    const char* name = (const char*)p;
    size_t nlen = 0;
    while (p + nlen < end && name[nlen])
        nlen++;
    if (p + nlen >= end)
        return 0;
    p += ALIGN_UP(nlen + 1, 4);

    struct dt_node node;
    memset(&node, 0, sizeof(node));
    node.name = name;
    if (depth == 0 || !strcmp(parent, "/"))
        snprintf(node.path, sizeof(node.path), "/%s", name);
    else
        snprintf(node.path, sizeof(node.path), "%s/%s", parent, name);
    if (depth == 0)
        snprintf(node.path, sizeof(node.path), "/");

    while (p + 4 <= end) {
        u32 tok = fdt_be32(p);
        p += 4;
        if (tok == 4)
            continue;
        if (tok == 3) {
            if (p + 8 > end)
                break;
            u32 plen = fdt_be32(p);
            u32 nameoff = fdt_be32(p + 4);
            p += 8;
            if (plen > (u32)(end - p) || nameoff >= dt_strings_size)
                break;
            const char* pname = (const char*)(dt_blob + dt_strings_off + nameoff);
            if (node.nprops < (int)ARRAY_SIZE(node.props)) {
                node.props[node.nprops].name = pname;
                node.props[node.nprops].data = p;
                node.props[node.nprops].len = plen;
                node.nprops++;
            }
            p += ALIGN_UP(plen, 4);
        } else if (tok == 1) {
            p -= 4;
            if (dt_walk_node(&p, end, node.path, depth + 1, fn, cookie))
                return 1;
        } else if (tok == 2) {
            if (fn && fn(&node, cookie))
                return 1;
            *pp = p;
            return 0;
        } else {
            break;
        }
    }
    *pp = p;
    return 0;
}

static int dt_walk(dt_node_fn fn, void* cookie) {
    if (dt_open() < 0)
        return -1;
    const u8* p = dt_blob + dt_struct_off;
    const u8* end = dt_blob + dt_total;
    while (p + 4 <= end) {
        u32 tok = fdt_be32(p);
        if (tok == 1) {
            if (dt_walk_node(&p, end, "/", 0, fn, cookie))
                return 1;
        } else if (tok == 9) {
            break;
        } else {
            p += 4;
        }
    }
    return 0;
}

struct dt_find_phandle_ctx {
    u64 reg;
    u32 phandle;
    int found;
};

static int dt_find_phandle_cb(const struct dt_node* node, void* cookie) {
    struct dt_find_phandle_ctx* c = (struct dt_find_phandle_ctx*)cookie;
    if (strstr(node->path, "/reserved-memory/"))
        return 0;
    const struct dt_prop* reg = dt_prop_get(node, "reg");
    const struct dt_prop* ph = dt_prop_get(node, "phandle");
    if (reg && reg->len >= 8 && ph && ph->len == 4 &&
            fdt_be64(reg->data) == c->reg) {
        c->phandle = fdt_be32(ph->data);
        c->found = 1;
        return 1;
    }
    return 0;
}

struct dt_collect_ctx {
    u32 phandle;
    bool normalize_dva;
    struct adt_reserved_map* out;
    int max;
    int count;
};

static u32 dt_node_kind(const char* name, u32 size) {
    if (!strncmp(name, "dcp_data", 8))
        return 0;
    if (!strncmp(name, "asc-firmware", 12)) {
        if (size >= 0x800000 && size < 0x900000)
            return 1; /* firmware __TEXT */
        if (size >= 0x300000 && size < 0x400000)
            return 0; /* firmware __DATA */
        return 2;
    }
    if (!strncmp(name, "region", 6))
        return 2;
    return 0;
}

static int dt_collect_reserved_cb(const struct dt_node* node, void* cookie) {
    struct dt_collect_ctx* c = (struct dt_collect_ctx*)cookie;
    if (strncmp(node->path, "/reserved-memory/", 17))
        return 0;
    const struct dt_prop* reg = dt_prop_get(node, "reg");
    const struct dt_prop* ia = dt_prop_get(node, "iommu-addresses");
    if (!reg || reg->len < 16 || !ia || (ia->len % 20))
        return 0;
    u64 phys = fdt_be64(reg->data);
    u64 reg_size = fdt_be64(reg->data + 8);
    for (u32 off = 0; off + 20 <= ia->len; off += 20) {
        u32 ph = fdt_be32(ia->data + off);
        if (ph != c->phandle)
            continue;
        u64 iova = fdt_be64(ia->data + off + 4);
        u64 size = fdt_be64(ia->data + off + 12);
        if (!size)
            size = reg_size;
        if (c->normalize_dva && iova < (1ULL << 36))
            iova |= (1ULL << 40);
        for (int i = 0; i < c->count; i++) {
            if (c->out[i].iova == iova && c->out[i].phys == phys)
                goto next_tuple;
        }
        if (c->count < c->max) {
            c->out[c->count].iova = iova;
            c->out[c->count].phys = phys;
            c->out[c->count].size = (u32)size;
            c->out[c->count].kind = dt_node_kind(node->name, (u32)size);
            c->count++;
        }
next_tuple:
        ;
    }
    return 0;
}

int adt_get_dt_reserved_maps(u64 controller_reg, bool normalize_dva,
        struct adt_reserved_map* out, int max) {
    if (!out || max <= 0)
        return -1;
    struct dt_find_phandle_ctx find;
    memset(&find, 0, sizeof(find));
    find.reg = controller_reg;
    if (dt_walk(dt_find_phandle_cb, &find) < 0 || !find.found)
        return -1;
    struct dt_collect_ctx c;
    memset(&c, 0, sizeof(c));
    c.phandle = find.phandle;
    c.normalize_dva = normalize_dva;
    c.out = out;
    c.max = max;
    if (dt_walk(dt_collect_reserved_cb, &c) < 0)
        return -1;
    return c.count;
}

struct dt_chosen_version_ctx {
    char version[32];
    int found;
};

static int dt_chosen_version_cb(const struct dt_node* node, void* cookie) {
    struct dt_chosen_version_ctx* c = (struct dt_chosen_version_ctx*)cookie;
    if (strcmp(node->path, "/chosen"))
        return 0;
    const struct dt_prop* p = dt_prop_get(node, "asahi,os-fw-version");
    if (p && p->len) {
        u32 len = p->len < sizeof(c->version) - 1 ? p->len : sizeof(c->version) - 1;
        memcpy(c->version, p->data, len);
        c->version[len] = 0;
        c->found = 1;
        return 1;
    }
    return 0;
}

static char root_compatible[256];
static int root_compatible_len;

static int dt_root_compat_cb(const struct dt_node* node, void* cookie) {
    (void)cookie;
    if (strcmp(node->path, "/"))
        return 0;
    const struct dt_prop* p = dt_prop_get(node, "compatible");
    if (p && p->len) {
        u32 len = p->len < sizeof(root_compatible) ? p->len : sizeof(root_compatible);
        memcpy(root_compatible, p->data, len);
        root_compatible_len = (int)len;
        return 1;
    }
    return 0;
}

static enum fw_version parse_fw_version(const char* s) {
    int major = 0, minor = 0;
    while (*s == ' ')
        s++;
    while (*s >= '0' && *s <= '9') {
        major = major * 10 + (*s - '0');
        s++;
    }
    if (*s != '.')
        return V13_5;
    s++;
    while (*s >= '0' && *s <= '9') {
        minor = minor * 10 + (*s - '0');
        s++;
    }
    if (major == 13 && minor <= 5)
        return (enum fw_version)(V13_0 + minor);
    if (major >= 20)
        return V13_5;
    return V13_5;
}

static int runtime_inited;

void adt_init_runtime(void) {
    if (runtime_inited)
        return;
    runtime_inited = 1;
    struct dt_chosen_version_ctx ver;
    memset(&ver, 0, sizeof(ver));
    if (dt_walk(dt_chosen_version_cb, &ver) >= 0 && ver.found)
        os_firmware.version = parse_fw_version(ver.version);
    (void)dt_walk(dt_root_compat_cb, NULL);
}

static struct adt_segment_ranges dcp_segments_rt[12];
static struct adt_segment_ranges dcpext0_segments_rt[12];
static struct adt_segment_ranges dcpext1_segments_rt[12];

static const void* build_dcp_segments(u64 controller_reg,
        const struct adt_segment_ranges* fallback, size_t fallback_bytes,
        struct adt_segment_ranges* out, u64 oslog_phys, u32* out_len) {
    struct adt_reserved_map maps[12];
    int n = adt_get_dt_reserved_maps(controller_reg, true, maps,
            (int)ARRAY_SIZE(maps));
    if (n <= 0) {
        memcpy(out, fallback, fallback_bytes);
        if (out_len)
            *out_len = (u32)fallback_bytes;
        return out;
    }
    u32 shift = 0;
    for (int i = 0; i < n; i++) {
        u64 low = maps[i].iova & ((1ULL << 36) - 1ULL);
        if (maps[i].phys == 0x100002a8000ULL && low >= 0x1c4c000ULL &&
                low <= 0x1c5c000ULL) {
            shift = (u32)(low - 0x1c4c000ULL);
            break;
        }
    }
    int cnt = 0;
    for (int i = 0; i < n && cnt < (int)ARRAY_SIZE(maps) - 1; i++) {
        out[cnt].phys = maps[i].phys;
        out[cnt].iova = 0;
        out[cnt].remap = maps[i].iova;
        out[cnt].size = maps[i].size;
        out[cnt].unk = maps[i].kind;
        cnt++;
    }
    if (oslog_phys) {
        bool have = false;
        for (int i = 0; i < cnt; i++)
            if (out[i].phys == oslog_phys)
                have = true;
        if (!have) {
            out[cnt].phys = oslog_phys;
            out[cnt].iova = 0;
            out[cnt].remap = oslog_phys + shift;
            out[cnt].size = 0x24000;
            out[cnt].unk = 0xa;
            cnt++;
        }
    }
    if (out_len)
        *out_len = (u32)(cnt * sizeof(*out));
    return out;
}

struct smc_gpio_fn {
    u32 phandle;
    char four_cc[4];
    u32 gpio;
    u32 unk;
};

static const struct smc_gpio_fn fn_dp2hdmi = {
    241, { '4', 'W', 'K', 'p' }, 0x67503161u /* 'gP1a' */, 0
};
static const struct smc_gpio_fn fn_hdmi = {
    241, { '4', 'W', 'K', 'p' }, 0x67503066u /* 'gP0f' */, 0x800000
};

const struct adt_property* adt_get_property(const void* a, int nodeoffset, const char* name) {
    (void)a; (void)nodeoffset; (void)name;
    return NULL;
}

const void* adt_getprop(const void* a, int nodeoffset, const char* name, u32* lenp) {
    (void)a;
    if (!name)
        return NULL;
    if (nodeoffset == N_AOP_NUB && !strcmp(name, "segment-ranges")) {
        if (lenp)
            *lenp = sizeof(aop_segments);
        return aop_segments;
    }
    if (nodeoffset == N_MAPPER_AOP && !strcmp(name, "reg")) {
        static u32 sid = 0;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_DCP_NUB && !strcmp(name, "segment-ranges")) {
        u32 len = 0;
        const void* p = build_dcp_segments(0x30ae00000ULL, dcp_segments,
                sizeof(dcp_segments), dcp_segments_rt, 0x10003f0c000ULL, &len);
        if (lenp)
            *lenp = len;
        return p;
    }
    if (nodeoffset == N_MAPPER_DCP && !strcmp(name, "reg")) {
        static u32 sid = 23;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_MAPPER_DISP0 && !strcmp(name, "reg")) {
        static u32 sid = 0;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_DCPEXT0_NUB && !strcmp(name, "segment-ranges")) {
        u32 len = 0;
        const void* p = build_dcp_segments(0x286e00000ULL, dcpext0_segments,
                sizeof(dcpext0_segments), dcpext0_segments_rt, 0x10003f30000ULL, &len);
        if (lenp)
            *lenp = len;
        return p;
    }
    if (nodeoffset == N_MAPPER_DCPEXT0 && !strcmp(name, "reg")) {
        static u32 sid = 23;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_MAPPER_DISPEXT0 && !strcmp(name, "reg")) {
        static u32 sid = 0;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_DCPEXT1_NUB && !strcmp(name, "segment-ranges")) {
        u32 len = 0;
        const void* p = build_dcp_segments(0x48ae00000ULL, dcpext1_segments,
                sizeof(dcpext1_segments), dcpext1_segments_rt, 0x10003f54000ULL, &len);
        if (lenp)
            *lenp = len;
        return p;
    }
    if (nodeoffset == N_MAPPER_DCPEXT1 && !strcmp(name, "reg")) {
        static u32 sid = 23;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_MAPPER_DISPEXT1 && !strcmp(name, "reg")) {
        static u32 sid = 0;
        if (lenp)
            *lenp = sizeof(sid);
        return &sid;
    }
    if (nodeoffset == N_DP2HDMI && !strcmp(name, "function-dp2hdmi_pwr_en")) {
        if (lenp)
            *lenp = sizeof(fn_dp2hdmi);
        return &fn_dp2hdmi;
    }
    if (nodeoffset == N_DP2HDMI && !strcmp(name, "function-hdmi_pwr_en")) {
        if (lenp)
            *lenp = sizeof(fn_hdmi);
        return &fn_hdmi;
    }
    if (nodeoffset == N_SMC && !strcmp(name, "asc-dram-mask"))
        return NULL;
    return NULL;
}

int adt_getprop_copy(const void* a, int nodeoffset, const char* name, void* out, size_t len) {
    u32 plen = 0;
    const void* p = adt_getprop(a, nodeoffset, name, &plen);
    if (!p && nodeoffset == N_DP2HDMI) {
        /* fall through for exact symbol below */
    }
    if (!p) {
        if (nodeoffset == N_DP2HDMI && !strcmp(name, "function-dp2hdmi_pwr_en")) {
            p = &fn_dp2hdmi;
            plen = sizeof(fn_dp2hdmi);
        } else if (nodeoffset == N_DP2HDMI && !strcmp(name, "function-hdmi_pwr_en")) {
            p = &fn_hdmi;
            plen = sizeof(fn_hdmi);
        }
    }
    if (!p || plen != len)
        return -1;
    memcpy(out, p, len);
    return 0;
}

bool adt_getprop_exact(const void* a, int nodeoffset, const char* name, void* out, size_t len) {
    return adt_getprop_copy(a, nodeoffset, name, out, len) == 0;
}

bool adt_is_compatible(const void* a, int nodeoffset, const char* compat) {
    (void)a;
    if (!compat)
        return false;
    if (nodeoffset == 0) {
        adt_init_runtime();
        const char* want = compat;
        if (!strcmp(compat, "J773gAP"))
            want = "apple,j773g";
        else if (!strcmp(compat, "J604AP") || !strcmp(compat, "J604"))
            want = "apple,j604";
        else if (!strcmp(compat, "J713AP") || !strcmp(compat, "J713"))
            want = "apple,j713";
        if (root_compatible_len > 0) {
            for (int off = 0; off < root_compatible_len; ) {
                const char* s = root_compatible + off;
                int len = 0;
                while (off + len < root_compatible_len && s[len]) len++;
                if (len && !strcmp(s, want))
                    return true;
                if (len && (!strcmp(want, "apple,j604") &&
                        (strstr(s, "j604") || strstr(s, "J604"))))
                    return true;
                if (len && (!strcmp(want, "apple,j773g") && strstr(s, "j773")) )
                    return true;
                off += len + 1;
            }
            return false;
        }
        return !strcmp(compat, "J604AP") || !strcmp(compat, "J604") ||
               !strcmp(compat, "apple,j604");
    }
    if (nodeoffset == N_DPTX_PHY)
        return !strcmp(compat, "dptx-phy,t8122");
    if (nodeoffset == N_ATCPHY0 || nodeoffset == N_ATCPHY1 ||
            nodeoffset == N_ATCPHY2 || nodeoffset == N_ATCPHY3)
        return !strcmp(compat, "atc-phy,t8132") ||
               !strcmp(compat, "atcphy,t8132");
    if (nodeoffset == N_DCP || nodeoffset == N_DCP_NUB)
        return !strcmp(compat, "apple,t8132-dcp") ||
               !strcmp(compat, "apple,dcp");
    if (nodeoffset == N_DCPEXT0 || nodeoffset == N_DCPEXT1)
        return !strcmp(compat, "apple,t8132-dcpext") ||
               !strcmp(compat, "apple,dcpext");
    if (nodeoffset == N_DART_DCP || nodeoffset == N_DART_DISP0 ||
            nodeoffset == N_DART_DCPEXT0 || nodeoffset == N_DART_DISPEXT0 ||
            nodeoffset == N_DART_DCPEXT1 || nodeoffset == N_DART_DISPEXT1)
        return !strcmp(compat, "dart,t8110");
    return false;
}

int adt_find_phandle_path(const void* a, const char* root_path, u32 phandle, int* adt_path,
        size_t max_depth, char* path_buf, size_t path_buf_size) {
    (void)a; (void)root_path; (void)path_buf; (void)path_buf_size;
    if (phandle == 241 && max_depth >= 2 && adt_path) {
        adt_path[0] = N_SMC;
        adt_path[1] = 0;
        return 0;
    }
    return -1;
}

int adt_get_reg(const void* a, int* path, const char* prop, int idx, u64* addr, u64* size) {
    (void)a;
    if (!path || !addr || !prop || strcmp(prop, "reg"))
        return -1;
    int node = path[0];
    static void* dcp_mmio;
    static void* dcp_ext0_mmio;
    static void* dcp_ext1_mmio;
    static void* smc_mmio;
    static void* phy_dptx_mmio;
    static void* phy_core_mmio;
    static void* ans_mmio;
    if (node == N_DCP) {
        if (idx == 0) {
            if (!dcp_mmio)
                dcp_mmio = m4_map_mmio(0x30ae00000ULL, 0x10000);
            if (!dcp_mmio)
                return -1;
            *addr = (u64)(uintptr_t)dcp_mmio;
            if (size)
                *size = 0x10000;
            return 0;
        }
        return -1;
    }
    if (node == N_DCPEXT0) {
        if (idx == 0) {
            if (!dcp_ext0_mmio)
                dcp_ext0_mmio = m4_map_mmio(0x286e00000ULL, 0x10000);
            if (!dcp_ext0_mmio)
                return -1;
            *addr = (u64)(uintptr_t)dcp_ext0_mmio;
            if (size)
                *size = 0x10000;
            return 0;
        }
        return -1;
    }
    if (node == N_DCPEXT1) {
        if (idx == 0) {
            if (!dcp_ext1_mmio)
                dcp_ext1_mmio = m4_map_mmio(0x48ae00000ULL, 0x10000);
            if (!dcp_ext1_mmio)
                return -1;
            *addr = (u64)(uintptr_t)dcp_ext1_mmio;
            if (size)
                *size = 0x10000;
            return 0;
        }
        return -1;
    }
    if (node == N_SMC) {
        if (idx == 0) {
            if (!smc_mmio)
                smc_mmio = m4_map_mmio(0x38c600000ULL, 0x90000);
            if (!smc_mmio)
                return -1;
            *addr = (u64)(uintptr_t)smc_mmio;
            if (size)
                *size = 0x90000;
            return 0;
        }
        if (idx == 1) {
            /* SMC shared-memory SRAM window (checked by smc.c). */
            *addr = 0x38de00000ULL;
            if (size)
                *size = 0x100000;
            return 0;
        }
        return -1;
    }
    if (node == N_DPTX_PHY) {
        if (idx == 0) {
            if (!phy_dptx_mmio)
                phy_dptx_mmio = m4_map_mmio(0x39a740000ULL, 0x10000);
            if (!phy_dptx_mmio)
                return -1;
            *addr = (u64)(uintptr_t)phy_dptx_mmio;
            if (size)
                *size = 0x10000;
            return 0;
        }
        if (idx == 1) {
            if (!phy_core_mmio)
                phy_core_mmio = m4_map_mmio(0x39a700000ULL, 0x4000);
            if (!phy_core_mmio)
                return -1;
            *addr = (u64)(uintptr_t)phy_core_mmio;
            if (size)
                *size = 0x4000;
            return 0;
        }
        return -1;
    }
    if (node == N_AOP) {
        if (idx == 0) {
            static void* aop_asc_mmio;
            if (!aop_asc_mmio)
                aop_asc_mmio = m4_map_mmio(0x390600000ULL, 0x9000);
            if (!aop_asc_mmio)
                return -1;
            *addr = (u64)(uintptr_t)aop_asc_mmio;
            if (size)
                *size = 0x9000;
            return 0;
        }
        return -1;
    }
    if (node == N_ANS) {
        if (idx == 0) {
            if (!ans_mmio)
                ans_mmio = m4_map_mmio(0x481600000ULL, 0x10000);
            if (!ans_mmio)
                return -1;
            *addr = (u64)(uintptr_t)ans_mmio;
            if (size)
                *size = 0x10000;
            return 0;
        }
        return -1;
    }
    if (node == N_MTP) {
        if (idx == 0) {
            static void* mtp_asc_mmio;
            if (!mtp_asc_mmio)
                mtp_asc_mmio = m4_map_mmio(0x394600000ULL, 0x88000);
            if (!mtp_asc_mmio)
                return -1;
            *addr = (u64)(uintptr_t)mtp_asc_mmio;
            if (size)
                *size = 0x88000;
            return 0;
        }
        return -1;
    }
    if (node == N_VRAM) {
        if (idx == 0) {
            *addr = 0x103e5300000ULL;
            if (size)
                *size = 0x854000;
            return 0;
        }
        return -1;
    }
    return -1;
}

int adt_setprop(void* a, int nodeoffset, const char* name, void* value, size_t len) {
    (void)a; (void)nodeoffset; (void)name; (void)value; (void)len;
    return 0;
}
