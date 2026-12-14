#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/mmio.h>

#define UART0 (_mmio_base)
#define UART_LSR (UART0 + (5 << 2))
#define UART_RBR (UART0 + (0 << 2))
#define UART_LSR_THRE 0x20
#define UART_LSR_DR 0x01

/* RX 环形缓冲:loop_step 轮询是唯一生产者,uart_read 是唯一消费者。 */
#define RXBUF_SIZE 256
static volatile uint32_t _rx_head = 0;
static volatile uint32_t _rx_tail = 0;
static uint8_t _rx_buf[RXBUF_SIZE];
static volatile bool _rx_wakeup = false;

static inline bool rx_empty(void) {
    return _rx_head == _rx_tail;
}

static inline void rx_push(uint8_t c) {
    uint32_t next = (_rx_head + 1) % RXBUF_SIZE;
    if(next == _rx_tail)
        return; /* 满:丢弃,避免覆盖未读字节 */
    _rx_buf[_rx_head] = c;
    _rx_head = next;
}

static inline uint8_t rx_pop(void) {
    uint8_t c = _rx_buf[_rx_tail];
    _rx_tail = (_rx_tail + 1) % RXBUF_SIZE;
    return c;
}

static void uart_putc(char c) {
    while((get32(UART_LSR) & UART_LSR_THRE) == 0)
        ;
    put32(UART_RBR, (uint8_t)c);
}

static int uart_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *node,
                     void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)node;
    (void)offset; (void)p;
    int i;
    for(i = 0; i < size; i++) {
        if(rx_empty())
            break;
        ((char*)buf)[i] = (char)rx_pop();
    }
    return (i == 0) ? VFS_ERR_RETRY : i;
}

static int uart_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *node,
                      const void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)offset; (void)p;
    const char *bytes = buf;
    for(int i = 0; i < size; i++)
        uart_putc(bytes[i] == '\r' ? '\n' : bytes[i]);
    return size;
}

/* 轮询收字节:loop_step 每 3ms 读走 RBR(清 LSR.DR)压入 RX 环形缓冲。
   不依赖 AIA 中断投递——K3 的 APLIC level 源 MSI 在 claim+disable+re-enable
   后不再重新触发(实测仅首个字节中断),故 RX 走轮询最稳。内核侧只使能 UART
   IER.ERBFI 让字节 latch 进 RBR,不使能 AIA 源 42,避免无人读 RBR 的中断风暴。 */
static void uart_poll_rx(void) {
    int rx = 0;
    while((get32(UART_LSR) & UART_LSR_DR) != 0) {
        rx_push((uint8_t)get32(UART_RBR));
        rx++;
    }
    if(rx)
        _rx_wakeup = true;
}

static int uart_loop_step(vdevice_t *dev, void *p) {
    (void)p;
    uart_poll_rx();
    if(_rx_wakeup) {
        vfs_wakeup(dev->mnt_info.node, VFS_EVT_RD);
        _rx_wakeup = false;
    }
    usleep(3000);
    return 0;
}

int main(int argc, char **argv) {
    const char *mnt_point = argc > 1 ? argv[1] : "/dev/tty1";
    _mmio_base = mmio_map();
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "k3_uart");
    dev.read = uart_read;
    dev.write = uart_write;
    dev.loop_step = uart_loop_step;

    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}