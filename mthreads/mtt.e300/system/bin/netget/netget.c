#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>

static uint64_t now_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000u + (uint64_t)tv.tv_usec / 1000u;
}

int main(int argc, char** argv) {
    setbuf(stdout, NULL);
    if (argc == 1) {
        size_t mb = 800;
        printf("netget: default alloconly %zu MiB\n", mb);
        uint8_t* big = (uint8_t*)malloc(mb << 20);
        if (big == NULL) { printf("netget: default alloc failed\n"); return 1; }
        big[0] = 1; big[(mb << 20) - 1] = 2;
        printf("netget: default alloc ok %p\n", (void*)big);
        while (1) sleep(10);
    }
    if (argc < 4) {
        printf("usage: netget <ip> <port> <path> | netget fill <path> <bytes>\n");
        return 1;
    }
    if (strcmp(argv[1], "alloconly") == 0) {
        if (argc < 3) { printf("usage: netget alloconly <MB>\n"); return 1; }
        size_t mb = (size_t)strtoull(argv[2], NULL, 0);
        printf("netget: alloconly %zu MiB\n", mb);
        uint8_t* big = (uint8_t*)malloc(mb << 20);
        if (big == NULL) { printf("netget: alloconly failed\n"); return 1; }
        big[0] = 1; big[(mb << 20) - 1] = 2;
        printf("netget: alloconly ok %p\n", (void*)big);
        while (1) sleep(10);
    }
    if (strcmp(argv[1], "allocsink") == 0) {
        if (argc < 5) { printf("usage: netget allocsink <MB> <ip> <port>\n"); return 1; }
        size_t mb = (size_t)strtoull(argv[2], NULL, 0);
        printf("netget: alloc %zu MiB\n", mb);
        uint8_t* big = (uint8_t*)malloc(mb << 20);
        if (big == NULL) { printf("netget: alloc failed\n"); return 1; }
        big[0] = 1; big[(mb << 20) - 1] = 2;
        printf("netget: alloc ok %p\n", (void*)big);
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) { printf("netget: socket failed\n"); return 1; }
        struct sockaddr_in a;
        memset(&a, 0, sizeof(a));
        a.sin_family = AF_INET;
        a.sin_port = htons((uint16_t)atoi(argv[4]));
        inet_pton(AF_INET, argv[3], &a.sin_addr);
        struct timeval tv = { 4, 0 };
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        int crc = connect(fd, (struct sockaddr*)&a, sizeof(a));
        printf("netget: connect rc=%d\n", crc);
        if (crc != 0) {
            printf("netget: connect failed\n"); close(fd); return 1;
        }
        size_t chunk = 256u * 1024u;
        uint8_t* buf = (uint8_t*)malloc(chunk);
        if (buf == NULL) { close(fd); return 1; }
        uint64_t total = 0, last = 0, t0 = now_ms();
        while (1) {
            ssize_t n = recv(fd, buf, chunk, 0);
            if (n <= 0) {
                printf("netget: allocsink recv rc=%ld errno=%d total=%llu\n",
                        (long)n, errno, (unsigned long long)total);
                break;
            }
            total += (uint64_t)n;
            if (total - last >= (64ull << 20)) {
                printf("netget: allocsink %llu MiB in %llu ms\n",
                        (unsigned long long)(total >> 20),
                        (unsigned long long)(now_ms() - t0));
                last = total;
            }
        }
        printf("netget: allocsink done %llu bytes\n", (unsigned long long)total);
        close(fd);
        return 0;
    }
    if (strcmp(argv[1], "fill") == 0) {
        const char* path = argv[2];
        uint64_t total_target = strtoull(argv[3], NULL, 0);
        int out = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (out < 0) { printf("netget: open %s failed\n", path); return 1; }
        size_t chunk = 256u * 1024u;
        uint8_t* buf = (uint8_t*)malloc(chunk);
        if (buf == NULL) { close(out); return 1; }
        memset(buf, 0x5a, chunk);
        uint64_t total = 0, last = 0, t0 = now_ms();
        while (total < total_target) {
            size_t n = (size_t)((total_target - total) < chunk ? (total_target - total) : chunk);
            ssize_t w = write(out, buf, n);
            if (w <= 0) {
                printf("netget: fill write failed at %llu\n", (unsigned long long)total);
                free(buf); close(out); return 1;
            }
            total += (uint64_t)w;
            if (total - last >= (64ull << 20)) {
                printf("netget: fill %llu MiB in %llu ms\n",
                        (unsigned long long)(total >> 20),
                        (unsigned long long)(now_ms() - t0));
                last = total;
            }
        }
        printf("netget: fill done %llu bytes\n", (unsigned long long)total);
        free(buf); close(out);
        return 0;
    }
    const char* ip;
    int port;
    const char* path;
    uint64_t prealloc = 0;
    int sink = 0;
    if (strcmp(argv[1], "sink") == 0) {
        if (argc < 4) { printf("usage: netget sink <ip> <port>\n"); return 1; }
        ip = argv[2];
        port = atoi(argv[3]);
        path = NULL;
        sink = 1;
    } else {
        ip = argv[1];
        port = atoi(argv[2]);
        path = argv[3];
        if (argc >= 5)
            prealloc = strtoull(argv[4], NULL, 0);
    }
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        printf("netget: socket failed\n");
        return 1;
    }
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, ip, &a.sin_addr) <= 0) {
        printf("netget: bad ip\n");
        close(fd);
        return 1;
    }
    if (connect(fd, (struct sockaddr*)&a, sizeof(a)) != 0) {
        printf("netget: connect failed\n");
        close(fd);
        return 1;
    }
    int out = -1;
    if (!sink) {
        out = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (out < 0) {
            printf("netget: open %s failed\n", path);
            close(fd);
            return 1;
        }
        if (prealloc > 0) {
            uint8_t z = 0;
            if (lseek(out, (off_t)(prealloc - 1), SEEK_SET) < 0 ||
                    write(out, &z, 1) != 1 ||
                    lseek(out, 0, SEEK_SET) < 0) {
                printf("netget: prealloc failed\n");
                close(out);
                close(fd);
                return 1;
            }
            printf("netget: preallocated %llu bytes\n",
                    (unsigned long long)prealloc);
        }
    }
    const size_t chunk = 256u * 1024u;
    uint8_t* buf = (uint8_t*)malloc(chunk);
    if (buf == NULL) {
        printf("netget: malloc failed\n");
        close(out);
        close(fd);
        return 1;
    }
    uint64_t total = 0;
    uint64_t last_print = 0;
    uint64_t t0 = now_ms();
    while (1) {
        ssize_t n = recv(fd, buf, chunk, 0);
        if (n <= 0)
            break;
        ssize_t off = 0;
        while (off < n && !sink) {
            ssize_t w = write(out, buf + off, (size_t)(n - off));
            if (w <= 0) {
                printf("netget: write failed at %llu\n", (unsigned long long)total);
                free(buf);
                close(out);
                close(fd);
                return 1;
            }
            off += w;
        }
        total += (uint64_t)n;
        if (total - last_print >= (64ull << 20)) {
            uint64_t dt = now_ms() - t0;
            printf("netget: %llu MiB in %llu ms\n",
                    (unsigned long long)(total >> 20), (unsigned long long)dt);
            last_print = total;
        }
    }
    uint64_t dt = now_ms() - t0;
    if (dt == 0)
        dt = 1;
    printf("netget: done %llu bytes in %llu ms (%llu KB/s)\n",
            (unsigned long long)total, (unsigned long long)dt,
            (unsigned long long)(total / dt));
    free(buf);
    if (out >= 0) close(out);
    close(fd);
    return 0;
}
