#include <ewoksys/vdevice.h>
#include <ewoksys/proto.h>
#include <stdio.h>
#include <unistd.h>

#define GPIO_CMD_READ   0x100
#define GPIO_CMD_WRITE  0x101
#define GPIO_CMD_CONFIG 0x102
#define GPIO_CMD_PULL   0x103
#define GPIO_INPUT  0
#define GPIO_OUTPUT 1
#define GPIO_PULL_UP 2

static int dc(int cmd, int no, int val, int *out) {
    proto_t in, ret;
    PF->init(&in); PF->init(&ret);
    PF->addi(&in, no);
    if(cmd == GPIO_CMD_WRITE || cmd == GPIO_CMD_CONFIG || cmd == GPIO_CMD_PULL)
        PF->addi(&in, val);
    int r = dev_cntl("/dev/gpio0", cmd, &in, &ret);
    if(out) *out = proto_read_int(&ret);
    return r;
}
int main(void) {
    int r139 = 0, v;
    int r = dc(GPIO_CMD_READ, 139, 0, &r139);
    dc(GPIO_CMD_CONFIG, 29, GPIO_OUTPUT, NULL);
    dc(GPIO_CMD_PULL, 29, GPIO_PULL_UP, NULL);
    dc(GPIO_CMD_WRITE, 29, 0, NULL);
    usleep(10000);
    int lo = 0;
    dc(GPIO_CMD_READ, 29, 0, &lo);
    dc(GPIO_CMD_WRITE, 29, 1, NULL);
    usleep(10000);
    int hi = 0;
    dc(GPIO_CMD_READ, 29, 0, &hi);
    printf("gpiotest: read139 r=%d v=%d pin29 lo=%d hi=%d\n",
            r, r139, lo, hi);
    v = r == 0 && r139 == 1 && lo == 0 && hi == 1;
    printf("gpiotest: ok=%d\n", v);
    return v ? 0 : 1;
}
