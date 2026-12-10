#include <stdint.h>
#include <string.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/mmio.h>

#define UART0 (_mmio_base)
#define UART_LSR (UART0 + (5 << 2))
#define UART_RBR (UART0 + (0 << 2))
#define UART_LSR_THRE 0x20
#define UART_LSR_DR 0x01

static void uart_putc(char c) {
    while((get32(UART_LSR) & UART_LSR_THRE) == 0)
        ;
    put32(UART_RBR, (uint8_t)c);
}

static int uart_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *node,
                     void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)size;
    (void)offset; (void)p;
    if((get32(UART_LSR) & UART_LSR_DR) == 0)
        return VFS_ERR_RETRY;
    *(char *)buf = (char)get32(UART_RBR);
    return 1;
}

static int uart_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *node,
                      const void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)offset; (void)p;
    const char *bytes = buf;
    for(int i = 0; i < size; i++)
        uart_putc(bytes[i] == '\r' ? '\n' : bytes[i]);
    return size;
}

int main(int argc, char **argv) {
    const char *mnt_point = argc > 1 ? argv[1] : "/dev/tty1";
    _mmio_base = mmio_map();
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "k3_uart");
    dev.read = uart_read;
    dev.write = uart_write;
    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}
