/* filecrc - 读文件算 CRC32+大小,验证板端大文件读取完整性。 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static uint32_t crc_table[256];
static void crc_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
        crc_table[i] = c;
    }
}

int main(int argc, char **argv) {
    if (argc < 2) { printf("usage: filecrc <file> [offset len]\n"); return 1; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { printf("open failed: %s\n", argv[1]); return 1; }
    crc_init();
    uint32_t crc = 0xFFFFFFFFU;
    uint64_t total = 0;
    static uint8_t buf[65536];
    size_t n;
    if (argc >= 4) {
        uint64_t off = strtoull(argv[2], 0, 10);
        uint64_t want = strtoull(argv[3], 0, 10);
        if (fseeko(f, (off_t)off, SEEK_SET) != 0) {
            printf("fseeko %llu failed\n", (unsigned long long)off);
            return 1;
        }
        while (want > 0 && (n = fread(buf, 1, want < sizeof(buf) ? (size_t)want : sizeof(buf), f)) > 0) {
            for (size_t i = 0; i < n; i++)
                crc = crc_table[(crc ^ buf[i]) & 0xFF] ^ (crc >> 8);
            total += n;
            want -= n;
        }
        printf("CRC32 %08x off %llu size %llu %s\n", crc ^ 0xFFFFFFFFU,
               (unsigned long long)off, (unsigned long long)total, argv[1]);
        fclose(f);
        return 0;
    }
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        for (size_t i = 0; i < n; i++)
            crc = crc_table[(crc ^ buf[i]) & 0xFF] ^ (crc >> 8);
        total += n;
    }
    fclose(f);
    printf("CRC32 %08x size %llu %s\n", crc ^ 0xFFFFFFFFU,
           (unsigned long long)total, argv[1]);
    return 0;
}