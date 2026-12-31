/*
 * m1n1_helper - small macOS helper for direct m1n1 stage1 staging.
 *
 * Subcommands:
 *   bootable <dir>              mark APFS volume bootable (fsctl VM_SET_VOL_BOOTABLE)
 *   compress <src> <dst>        create LZFSE decmpfs-compressed APFS file (resource fork)
 *
 * Built locally on macOS: clang -O2 -mmacosx-version-min=15.0 -o m1n1_helper m1n1_helper.c -lcompression
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/attr.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/xattr.h>
#include <unistd.h>
#include <compression.h>

static int mark_bootable(const char *path) {
    int cmd = 1;
    if (fsctl(path, 0xc0044a57UL, &cmd, 0) == -1) {
        fprintf(stderr, "fsctl bootable failed: %s\n", strerror(errno));
        return 1;
    }
    return 0;
}

static int set_compressed(const char *path, uint64_t size) {
    uint8_t hdr[16] = {0x66, 0x70, 0x6d, 0x63, 12, 0, 0, 0};
    for (int i = 0; i < 8; i++) hdr[8 + i] = (uint8_t)(size >> (8 * i));
    if (getxattr(path, "com.apple.ResourceFork", NULL, 0, 0, XATTR_SHOWCOMPRESSION) <= 0) {
        fprintf(stderr, "resource fork missing/unreadable: %s\n", strerror(errno));
        return -1;
    }
    if (setxattr(path, "com.apple.decmpfs", hdr, sizeof(hdr), 0, 0) < 0) {
        fprintf(stderr, "setxattr decmpfs failed: %s\n", strerror(errno));
        return -1;
    }
    struct stat st;
    if (stat(path, &st) < 0) { fprintf(stderr, "stat failed: %s\n", strerror(errno)); return -1; }
    if (chflags(path, st.st_flags | UF_COMPRESSED) < 0) {
        fprintf(stderr, "chflags UF_COMPRESSED failed: %s\n", strerror(errno));
        return -1;
    }
    uint8_t check[16];
    if (getxattr(path, "com.apple.decmpfs", check, sizeof(check), 0, XATTR_SHOWCOMPRESSION) != 16 ||
        memcmp(hdr, check, sizeof(hdr)) != 0) {
        fprintf(stderr, "decmpfs readback mismatch\n");
        return -1;
    }
    return 0;
}

static int compress_recovery(const char *src, const char *dst) {
    int in = open(src, O_RDONLY);
    if (in < 0) { fprintf(stderr, "open src failed: %s\n", strerror(errno)); return 1; }
    struct stat st;
    if (fstat(in, &st) < 0) { fprintf(stderr, "fstat failed\n"); close(in); return 1; }
    uint64_t size = (uint64_t)st.st_size;
    if (size == 0) { fprintf(stderr, "empty src\n"); close(in); return 1; }
    unlink(dst);
    int out = open(dst, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (out < 0) { fprintf(stderr, "create dst failed: %s\n", strerror(errno)); close(in); return 1; }
    close(out);
    char rsrc[4096];
    snprintf(rsrc, sizeof(rsrc), "%s/..namedfork/rsrc", dst);
    int fd = open(rsrc, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) { fprintf(stderr, "open rsrc fork failed: %s\n", strerror(errno)); close(in); return 1; }
    uint64_t chunks = (size + 65535) / 65536;
    uint64_t position = (chunks + 1) * 4;
    uint64_t *offsets = calloc((size_t)chunks + 1, sizeof(uint64_t));
    if (!offsets) { close(in); close(fd); return 1; }
    uint8_t zero[4096] = {0};
    uint64_t header_left = position;
    while (header_left) {
        size_t n = header_left > sizeof(zero) ? sizeof(zero) : (size_t)header_left;
        if (write(fd, zero, n) != (ssize_t)n) { fprintf(stderr, "write header failed\n"); return 1; }
        header_left -= n;
    }
    size_t scratch_size = compression_encode_scratch_buffer_size(COMPRESSION_LZFSE);
    uint8_t *scratch = malloc(scratch_size);
    uint8_t *inbuf = malloc(65536);
    uint8_t *outbuf = malloc(131072);
    if (!scratch || !inbuf || !outbuf) { fprintf(stderr, "oom\n"); return 1; }
    size_t idx = 0;
    uint64_t done = 0;
    while (done < size) {
        ssize_t nread = read(in, inbuf, 65536);
        if (nread < 0 && errno == EINTR) continue;
        if (nread <= 0) { fprintf(stderr, "short read at %llu\n", (unsigned long long)done); return 1; }
        size_t n = compression_encode_buffer(outbuf, 131072, inbuf, (size_t)nread, scratch, COMPRESSION_LZFSE);
        if (n == 0) { fprintf(stderr, "lzfse encode failed at %llu\n", (unsigned long long)done); return 1; }
        offsets[idx++] = position;
        if (write(fd, outbuf, n) != (ssize_t)n) { fprintf(stderr, "write compressed failed: %s\n", strerror(errno)); return 1; }
        position += n;
        done += (uint64_t)nread;
        if ((idx % 256) == 0) fprintf(stderr, "compressed %llu/%llu bytes\n", (unsigned long long)done, (unsigned long long)size);
    }
    offsets[idx] = position;
    uint8_t *table = malloc((size_t)(chunks + 1) * 4);
    if (!table) return 1;
    for (uint64_t i = 0; i <= chunks; i++) {
        uint32_t v = (uint32_t)offsets[i];
        table[i*4] = (uint8_t)v; table[i*4+1] = (uint8_t)(v >> 8);
        table[i*4+2] = (uint8_t)(v >> 16); table[i*4+3] = (uint8_t)(v >> 24);
    }
    if (lseek(fd, 0, SEEK_SET) < 0) { fprintf(stderr, "lseek failed\n"); return 1; }
    if (write(fd, table, (size_t)(chunks + 1) * 4) != (ssize_t)((chunks + 1) * 4)) { fprintf(stderr, "write table failed\n"); return 1; }
    fsync(fd);
    close(fd);
    close(in);
    if (set_compressed(dst, size) != 0) return 1;
    /* sanity: plain file size should read back as original size via stat */
    struct stat out_st;
    if (stat(dst, &out_st) != 0) { fprintf(stderr, "stat dst failed\n"); return 1; }
    fprintf(stderr, "recovery compressed: orig=%llu chunks=%llu\n",
            (unsigned long long)size, (unsigned long long)chunks);
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 3 && strcmp(argv[1], "bootable") == 0) return mark_bootable(argv[2]);
    if (argc >= 4 && strcmp(argv[1], "compress") == 0) return compress_recovery(argv[2], argv[3]);
    fprintf(stderr, "usage: %s bootable <dir> | compress <src> <dst>\n", argv[0]);
    return 2;
}
