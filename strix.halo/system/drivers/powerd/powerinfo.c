#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
int main(void) {
    int fd = open("/dev/power0", O_RDONLY);
    if(fd < 0) {
        printf("powerinfo: open failed\n");
        return 1;
    }
    uint8_t b[4] = {0};
    int n = read(fd, b, 3);
    printf("powerinfo: n=%d raw=%02x %02x %02x valid=%u ac=%u batt=%u\n",
            n, (unsigned)b[0], (unsigned)b[1], (unsigned)b[2],
            (unsigned)b[0], (unsigned)b[1], (unsigned)b[2]);
    close(fd);
    return n == 3 ? 0 : 1;
}
