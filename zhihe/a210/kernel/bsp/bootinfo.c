/* SPDX-License-Identifier: Apache-2.0 */

#include "bootinfo.h"

#define FDT_MAGIC UINT32_C(0xd00dfeed)
#define FDT_HEADER_SIZE 40U
#define PAGE_MASK UINT64_C(4095)

enum {
    FDT_BEGIN_NODE = 1,
    FDT_END_NODE = 2,
    FDT_PROP = 3,
    FDT_NOP = 4,
    FDT_END = 9,
};

enum node_group {
    OTHER,
    MEMORY,
    CPUS,
    RESERVED_MEMORY,
    SOC,
};

struct vipcore_node {
    const uint8_t *reg;
    size_t reg_len;
    uint32_t irq;
    bool compatible;
    bool enabled;
    bool extended_irq;
};

struct soc_bus {
    unsigned address_cells;
    unsigned size_cells;
    bool identity_ranges;
    bool enabled;
    struct vipcore_node child;
};

struct parser {
    struct a210_bootinfo info;
    uint64_t kernel_end;
    const uint8_t *strings;
    size_t strings_size;
    bool is_a210;
    unsigned address_cells;
    unsigned size_cells;
    unsigned reserve_address_cells;
    unsigned reserve_size_cells;
    struct soc_bus soc;
    bool vipcore_seen;
};

static uint32_t read32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static uint64_t read64(const uint8_t *p) {
    return ((uint64_t)read32(p) << 32) | read32(p + 4);
}

static uint64_t read_cells(const uint8_t *p, unsigned cells) {
    return cells == 2 ? read64(p) : read32(p);
}

static size_t string_length(const uint8_t *s, size_t limit) {
    size_t len = 0;
    while (len < limit && s[len] != 0) {
        ++len;
    }
    return len;
}

static bool name_is(const uint8_t *name, size_t len, const char *expected) {
    size_t i = 0;
    while (i < len && expected[i] != 0 && name[i] == (uint8_t)expected[i]) {
        ++i;
    }
    return i == len && expected[i] == 0;
}

static bool match_compatible(const uint8_t *data, size_t len,
                             const char *expected, bool *matched) {
    while (len != 0) {
        const size_t n = string_length(data, len);
        if (n == len) {
            return false;
        }
        if (name_is(data, n, expected)) {
            *matched = true;
        }
        data += n + 1;
        len -= n + 1;
    }
    return true;
}

static bool read_cell_count(const uint8_t *data, size_t len, unsigned *cells) {
    if (len != 4) {
        return false;
    }
    const uint32_t n = read32(data);
    if (n != 1 && n != 2) {
        return false;
    }
    *cells = n;
    return true;
}

/* The boot allocator needs one contiguous prefix of RAM. Keep all memory
 * from the first reservation onward out of that allocator. */
static bool reserve(struct parser *state, uint64_t start, uint64_t size) {
    if (size == 0) {
        return true;
    }
    if (size > UINT64_MAX - start) {
        return false;
    }
    const uint64_t end = start + size;
    if (start < state->kernel_end && end > A210_KERNEL_START) {
        return false;
    }
    if (start < state->info.alloc_end && end > A210_KERNEL_START) {
        state->info.alloc_end = start;
    }
    return true;
}

static bool read_ranges(struct parser *state, const uint8_t *data, size_t len,
                       bool reserved) {
    const unsigned ac = reserved ? state->reserve_address_cells : state->address_cells;
    const unsigned sc = reserved ? state->reserve_size_cells : state->size_cells;
    const size_t stride = 4U * (ac + sc);
    if (len == 0 || len % stride != 0) {
        return false;
    }
    for (size_t i = 0; i < len; i += stride) {
        const uint64_t start = read_cells(data + i, ac);
        const uint64_t size = read_cells(data + i + 4U * ac, sc);
        if (reserved) {
            if (!reserve(state, start, size)) {
                return false;
            }
            continue;
        }
        if (size > UINT64_MAX - start) {
            return false;
        }
        const uint64_t end = start + size;
        if (start <= A210_RAM_BASE && end >= state->kernel_end) {
            if (state->info.ram_end != 0) {
                return false;
            }
            state->info.ram_start = start;
            state->info.ram_end = end;
        }
    }
    return true;
}

static bool enabled_status(const uint8_t *data, size_t len) {
    return len > 0 && data[len - 1] == 0 &&
           (name_is(data, len - 1, "okay") || name_is(data, len - 1, "ok"));
}

static void vipcore_property(struct vipcore_node *node, const uint8_t *name,
                             size_t name_len, const uint8_t *data, size_t len) {
    if (name_is(name, name_len, "compatible")) {
        bool match = false;
        node->compatible = match_compatible(data, len, "verisilicon,vipcore0",
                                            &match) && match;
    } else if (name_is(name, name_len, "status")) {
        node->enabled = enabled_status(data, len);
    } else if (name_is(name, name_len, "reg")) {
        node->reg = data;
        node->reg_len = len;
    } else if (name_is(name, name_len, "interrupts")) {
        node->irq = len == 4 ? read32(data) : 0;
    } else if (name_is(name, name_len, "interrupts-extended")) {
        node->extended_irq = true;
    }
}

static void record_vipcore(struct parser *state) {
    const struct soc_bus *bus = &state->soc;
    const struct vipcore_node *node = &bus->child;
    if (!bus->enabled || !node->enabled || !node->compatible) {
        return;
    }

    /* A210 firmware describes a single VIPLite core on the identity-mapped
     * /soc bus. Leave ambiguous or unfamiliar layouts undiscovered. */
    if (state->vipcore_seen) {
        state->info.vipcore = (struct a210_vipcore){0};
        return;
    }
    state->vipcore_seen = true;
    const unsigned ac = bus->address_cells;
    const unsigned sc = bus->size_cells;
    if (!bus->identity_ranges || !ac || !sc || !node->irq || node->extended_irq ||
        node->reg_len != 4U * (ac + sc)) {
        return;
    }

    const uint64_t base = read_cells(node->reg, ac);
    const uint64_t size = read_cells(node->reg + 4U * ac, sc);
    if (base != 0 && size != 0 && size <= UINT64_MAX - base) {
        state->info.vipcore = (struct a210_vipcore){base, size, node->irq};
    }
}

static bool property(struct parser *state, unsigned depth, enum node_group group,
                     const uint8_t *name, size_t name_len,
                     const uint8_t *data, size_t len) {
    const bool is_address = name_is(name, name_len, "#address-cells");
    const bool is_size = name_is(name, name_len, "#size-cells");

    if (depth == 1) {
        if (is_address) {
            return read_cell_count(data, len, &state->address_cells);
        }
        if (is_size) {
            return read_cell_count(data, len, &state->size_cells);
        }
        if (name_is(name, name_len, "compatible")) {
            return match_compatible(data, len, "zhihe,a210", &state->is_a210);
        }
    }
    if (group == SOC && depth == 2) {
        if (is_address) {
            if (!read_cell_count(data, len, &state->soc.address_cells))
                state->soc.address_cells = 0;
        } else if (is_size) {
            if (!read_cell_count(data, len, &state->soc.size_cells))
                state->soc.size_cells = 0;
        } else if (name_is(name, name_len, "ranges")) {
            state->soc.identity_ranges = len == 0;
        } else if (name_is(name, name_len, "status")) {
            state->soc.enabled = enabled_status(data, len);
        }
    } else if (group == SOC && depth == 3) {
        vipcore_property(&state->soc.child, name, name_len, data, len);
    }
    if (depth == 2 && group == RESERVED_MEMORY) {
        if (is_address) {
            return read_cell_count(data, len, &state->reserve_address_cells);
        }
        if (is_size) {
            return read_cell_count(data, len, &state->reserve_size_cells);
        }
        if (name_is(name, name_len, "ranges")) {
            return len == 0;
        }
    }
    if ((depth == 2 && group == MEMORY) || (depth == 3 && group == RESERVED_MEMORY)) {
        /* Size-only reserved-memory nodes ask the OS to allocate a region.
         * The initial port does not activate the devices making those requests. */
        if (name_is(name, name_len, "reg")) {
            return read_ranges(state, data, len, group == RESERVED_MEMORY);
        }
    }
    if (depth == 2 && group == CPUS && name_is(name, name_len, "timebase-frequency")) {
        if (len != 4 || read32(data) == 0) {
            return false;
        }
        state->info.timebase_frequency = read32(data);
    }
    return true;
}

static bool read_structure(struct parser *state, const uint8_t *p, size_t len) {
    const uint8_t *end = p + len;
    unsigned depth = 0;
    bool saw_root = false;
    bool reading_properties = false;
    enum node_group group = OTHER;

    while (end - p >= 4) {
        const uint32_t token = read32(p);
        p += 4;
        if (token == FDT_BEGIN_NODE) {
            const size_t n = string_length(p, (size_t)(end - p));
            const size_t skip = (n + 4U) & ~(size_t)3U;
            if (skip > (size_t)(end - p)) {
                return false;
            }
            if (depth == 0) {
                if (saw_root || n != 0) {
                    return false;
                }
                saw_root = true;
            } else if (depth == 1) {
                group = OTHER;
                if (name_is(p, n, "memory") || (n > 7 && p[6] == '@' && name_is(p, 6, "memory"))) {
                    group = MEMORY;
                } else if (name_is(p, n, "cpus")) {
                    group = CPUS;
                } else if (name_is(p, n, "soc")) {
                    group = SOC;
                    state->soc = (struct soc_bus){ .enabled = true };
                } else if (name_is(p, n, "reserved-memory")) {
                    group = RESERVED_MEMORY;
                    state->reserve_address_cells = state->address_cells;
                    state->reserve_size_cells = state->size_cells;
                }
            } else if (depth == 2 && group == SOC) {
                state->soc.child = (struct vipcore_node){ .enabled = true };
            }
            ++depth;
            p += skip;
            reading_properties = true;
        } else if (token == FDT_END_NODE) {
            if (depth == 0) {
                return false;
            }
            if (depth == 3 && group == SOC) {
                record_vipcore(state);
            }
            --depth;
            reading_properties = false;
        } else if (token == FDT_PROP) {
            if (!reading_properties || end - p < 8) {
                return false;
            }
            const size_t value_len = read32(p);
            const size_t name_off = read32(p + 4);
            p += 8;
            if (value_len > (size_t)(end - p) || name_off >= state->strings_size) {
                return false;
            }
            const size_t skip = (value_len + 3U) & ~(size_t)3U;
            const uint8_t *name = state->strings + name_off;
            const size_t room = state->strings_size - name_off;
            const size_t name_len = string_length(name, room);
            if (skip > (size_t)(end - p) || name_len == room ||
                !property(state, depth, group, name, name_len, p, value_len)) {
                return false;
            }
            p += skip;
        } else if (token == FDT_END) {
            return saw_root && depth == 0;
        } else if (token != FDT_NOP) {
            return false;
        }
    }
    return false;
}

bool a210_bootinfo_parse(const void *fdt, size_t accessible_bytes,
                       uint64_t fdt_phys, uint64_t kernel_end,
                       struct a210_bootinfo *info) {
    if (fdt == NULL || info == NULL || accessible_bytes < FDT_HEADER_SIZE ||
        kernel_end <= A210_KERNEL_START || kernel_end >= A210_RAM_LIMIT) {
        return false;
    }
    const uint8_t *header = fdt;
    const size_t total = read32(header + 4);
    const size_t structure = read32(header + 8);
    const size_t strings = read32(header + 12);
    const size_t memreserve = read32(header + 16);
    const size_t strings_len = read32(header + 32);
    const size_t structure_len = read32(header + 36);
    if (read32(header) != FDT_MAGIC || read32(header + 20) < 17 ||
        read32(header + 24) > 17 || total > accessible_bytes || strings > total ||
        strings_len > total - strings || structure > strings ||
        structure_len > strings - structure || (structure & 3U) != 0 ||
        memreserve < FDT_HEADER_SIZE || memreserve > structure || (memreserve & 7U) != 0) {
        return false;
    }
    struct parser state = {
        .info = { .alloc_end = A210_RAM_LIMIT, .timebase_frequency = A210_TIMEBASE_HZ },
        .kernel_end = kernel_end,
        .strings = header + strings,
        .strings_size = strings_len,
        .address_cells = 2,
        .size_cells = 1,
    };
    if (!reserve(&state, fdt_phys, total)) {
        return false;
    }
    size_t pos = memreserve;
    for (;;) {
        if (structure - pos < 16) {
            return false;
        }
        const uint64_t start = read64(header + pos);
        const uint64_t size = read64(header + pos + 8);
        if (start == 0 && size == 0) {
            break;
        }
        if (!reserve(&state, start, size)) {
            return false;
        }
        pos += 16;
    }
    if (!read_structure(&state, header + structure, structure_len) ||
        !state.is_a210 || state.info.ram_end == 0) {
        return false;
    }
    if (state.info.ram_end < state.info.alloc_end) {
        state.info.alloc_end = state.info.ram_end;
    }
    state.info.alloc_end &= ~PAGE_MASK;
    if (state.info.alloc_end <= ((kernel_end + PAGE_MASK) & ~PAGE_MASK)) {
        return false;
    }
    *info = state.info;
    return true;
}
