#include <bsp/bsp_amdgpu.h>
#include <string.h>

#define BINARY_SIGNATURE 0x28211407u
#define IP_SIGNATURE 0x53445049u
#define IP_HEADER_SIZE 80u

static uint16_t le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t checksum(const uint8_t *p, uint32_t size) {
    uint16_t sum = 0;
    for (uint32_t i = 0; i < size; i++)
        sum = (uint16_t)(sum + p[i]);
    return sum;
}

static int ip_table(const uint8_t *p, uint32_t size, uint32_t *offset,
        uint32_t *table_size) {
    if (!p || size < 12 || le32(p) != BINARY_SIGNATURE)
        return -1;
    uint32_t bytes = le16(p + 10);
    uint16_t version = le16(p + 4);
    uint32_t start, tables;
    if (version == 1) {
        start = 12;
        tables = 6;
    } else if (version == 2) {
        if (size < 16)
            return -1;
        start = 16;
        tables = le16(p + 12);
    } else {
        return -1;
    }
    if (bytes > size || bytes < start || tables == 0 ||
            tables > (bytes - start) / 8 ||
            checksum(p + 10, bytes - 10) != le16(p + 8))
        return -1;
    uint32_t off = le16(p + start);
    if (off < start + tables * 8 || off > bytes || bytes - off < IP_HEADER_SIZE ||
            le32(p + off) != IP_SIGNATURE)
        return -1;
    uint32_t count = le16(p + off + 6);
    uint16_t ip_version = le16(p + off + 4);
    if (ip_version < 1 || ip_version > 4 || count < IP_HEADER_SIZE ||
            count > bytes - off || le16(p + off + 12) > 16 ||
            checksum(p + off, count) != le16(p + start + 2))
        return -1;
    *offset = off;
    *table_size = count;
    return (int)bytes;
}

static int scan_ips(const uint8_t *p, uint32_t off, uint32_t count,
        uint16_t die, uint16_t hw_id, uint8_t instance, bsp_amdgpu_ip_t *out) {
    uint32_t end = off + count;
    const uint8_t *header = p + off;
    uint16_t version = le16(header + 4);
    bool wide = version == 4 && (header[78] & 1);
    uint32_t width = wide ? 8 : 4;
    uint16_t dies = le16(header + 12);
    bool found = false;
    bsp_amdgpu_ip_t match = {0};
    for (uint16_t i = 0; i < dies; i++) {
        uint16_t id = le16(header + 14 + i * 4);
        uint32_t pos = le16(header + 16 + i * 4);
        if (id != i || pos < off + IP_HEADER_SIZE || pos > end || end - pos < 4 ||
                le16(p + pos) != id)
            return -1;
        uint16_t ips = le16(p + pos + 2);
        pos += 4;
        for (uint16_t j = 0; j < ips; j++) {
            if (pos > end || end - pos < 8)
                return -1;
            const uint8_t *entry = p + pos;
            uint32_t bytes = 8 + entry[3] * width;
            if (bytes > end - pos)
                return -1;
            if (out && id == die && le16(entry) == hw_id && entry[2] == instance) {
                if (found)
                    return -1;
                found = true;
                match.die_id = id;
                match.hw_id = hw_id;
                match.instance = instance;
                match.major = entry[4];
                match.minor = entry[5];
                match.revision = entry[6];
                match.sub_revision = version >= 3 ? entry[7] & 15 : 0;
                match.variant = version >= 3 ? entry[7] >> 4 : 0;
                match.base_count = entry[3];
                match.bases_64bit = wide;
                match.bases = entry + 8;
            }
            pos += bytes;
        }
    }
    if (!out)
        return 0;
    if (!found)
        return -2;
    *out = match;
    return 0;
}

int32_t bsp_amdgpu_discovery_validate(const void *data, uint32_t size) {
    uint32_t off, count;
    int bytes = ip_table(data, size, &off, &count);
    if (bytes < 0 || scan_ips(data, off, count, 0, 0, 0, NULL) != 0)
        return -1;
    return bytes;
}

int32_t bsp_amdgpu_discovery_ip(const void *data, uint32_t size, uint16_t die,
        uint16_t hw_id, uint8_t instance, bsp_amdgpu_ip_t *ip) {
    if (!ip)
        return -1;
    uint32_t off, count;
    if (ip_table(data, size, &off, &count) < 0)
        return -1;
    return scan_ips(data, off, count, die, hw_id, instance, ip);
}

uint32_t bsp_amdgpu_ip_reg_base(const bsp_amdgpu_ip_t *ip, uint32_t index) {
    if (!ip || index >= ip->base_count)
        return UINT32_MAX;
    uint32_t base = le32(ip->bases + index * (ip->bases_64bit ? 8 : 4));
    return ip->bases_64bit ? base & 0x3FFFFFFFu : base;
}

int32_t bsp_amdgpu_discovery_table(const void *data, uint32_t size,
        uint32_t table_id, const uint8_t **table, uint32_t *table_size) {
    const uint8_t *p = (const uint8_t *)data;
    if (!p || !table || !table_size || size < 12 ||
            le32(p) != BINARY_SIGNATURE)
        return -1;
    uint32_t bytes = le16(p + 10);
    uint16_t version = le16(p + 4);
    uint32_t start, tables;
    if (version == 1) {
        start = 12;
        tables = 6;
    } else if (version == 2) {
        if (size < 16)
            return -1;
        start = 16;
        tables = le16(p + 12);
    } else {
        return -1;
    }
    if (bytes > size || bytes < start || tables == 0 ||
            tables > (bytes - start) / 8 ||
            checksum(p + 10, bytes - 10) != le16(p + 8))
        return -1;
    for (uint32_t i = 0; i < tables; i++) {
        const uint8_t *info = p + start + i * 8;
        uint32_t off = le16(info);
        uint32_t len = le16(info + 4);
        if (off == 0 && len == 0)
            continue;
        if (off > bytes || len > bytes - off || len < 4)
            return -1;
        if (le32(p + off) == table_id) {
            *table = p + off;
            *table_size = len;
            return 0;
        }
    }
    return -1;
}
