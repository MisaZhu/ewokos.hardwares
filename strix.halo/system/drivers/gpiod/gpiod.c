/* AMD GPIO user-space service: READ {no}, WRITE {no,val}, CONFIG {no,sel}, PULL {no,dir}. */
#include <bsp/bsp_gpio.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <stdint.h>
#include <string.h>

#define GPIO_CMD_READ   0x100
#define GPIO_CMD_WRITE  0x101
#define GPIO_CMD_CONFIG 0x102
#define GPIO_CMD_PULL   0x103

static int gpio_dcntl(vdevice_t* dev, int from_pid, int cmd,
        proto_t* in, proto_t* ret, void* p) {
    (void)dev; (void)from_pid; (void)p;
    if(!in || !ret)
        return -1;
    int32_t no = proto_read_int(in);
    if(cmd == GPIO_CMD_READ) {
        PF->addi(ret, bsp_gpio_read(no));
        return 0;
    }
    if(cmd == GPIO_CMD_WRITE) {
        bsp_gpio_write(no, proto_read_int(in));
        PF->addi(ret, 0);
        return 0;
    }
    if(cmd == GPIO_CMD_CONFIG) {
        bsp_gpio_config(no, proto_read_int(in));
        PF->addi(ret, 0);
        return 0;
    }
    if(cmd == GPIO_CMD_PULL) {
        bsp_gpio_pull(no, proto_read_int(in));
        PF->addi(ret, 0);
        return 0;
    }
    return -1;
}
int main(int argc, char** argv) {
    const char* node = argc > 1 ? argv[1] : "/dev/gpio0";
    bsp_gpio_init();
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "AMD GPIO");
    dev.dev_cntl = gpio_dcntl;
    device_run(&dev, node, FS_TYPE_CHAR, 0666, false);
    return 0;
}
