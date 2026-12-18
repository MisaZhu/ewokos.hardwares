#include <x86_platform.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include <errno.h>

int main(int argc, char **argv) {
    (void)argv;
    if (argc != 1) {
        fprintf(stderr, "usage: kmsg\n");
        return 1;
    }
    char *data = (char*)malloc(X86_KMSG_MAX_BYTES);
    if (data == NULL) {
        fprintf(stderr, "kmsg: allocation failed\n");
        return 1;
    }
    int64_t length = (int64_t)syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_KMSG_READ,
            (ewokos_addr_t)data, X86_KMSG_MAX_BYTES);
    if (length < 0) {
        fprintf(stderr, "kmsg: kernel log unavailable (root required)\n");
        free(data);
        return 1;
    }
    uint32_t offset = 0;
    while (offset < (uint32_t)length) {
        uint32_t chunk = (uint32_t)length - offset;
        if (chunk > 4096) chunk = 4096;
        ssize_t written = write(STDOUT_FILENO, data + offset, chunk);
        if (written < 0 && errno == EINTR) continue;
        if (written <= 0) {
            fprintf(stderr, "kmsg: write failed\n");
            free(data);
            return 1;
        }
        offset += (uint32_t)written;
    }
    free(data);
    return 0;
}
