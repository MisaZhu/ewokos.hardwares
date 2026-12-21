#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/mmio.h>

/*
 * MTT E300 serial console on uart7 (serial@47000, ns16550a, reg-shift 2,
 * reg-io-width 4, 100MHz).  This is U-Boot's debug UART and Linux ttyS0;
 * U-Boot leaves it at 115200 8N1, so only the TX/RX data path is driven.
 */
#define UART7_OFF 0x47000u
#define UART7 (_mmio_base + UART7_OFF)
#define UART_RBR (UART7 + (0 << 2))
#define UART_LSR (UART7 + (5 << 2))
#define UART_LSR_THRE 0x20
#define UART_LSR_DR   0x01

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
    if (next == _rx_tail)
        return;
    _rx_buf[_rx_head] = c;
    _rx_head = next;
}

static inline uint8_t rx_pop(void) {
    uint8_t c = _rx_buf[_rx_tail];
    _rx_tail = (_rx_tail + 1) % RXBUF_SIZE;
    return c;
}

static void uart_putc(char c) {
    for (volatile uint32_t i = 0; i < 1000000; i++) {
        if (get32(UART_LSR) & UART_LSR_THRE)
            break;
    }
    put32(UART_RBR, (uint32_t)(uint8_t)c);
}

static int uart_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
                     void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)node;
    (void)offset; (void)p;
    int i;
    for (i = 0; i < size; i++) {
        if (rx_empty())
            break;
        ((char*)buf)[i] = (char)rx_pop();
    }
    return (i == 0) ? VFS_ERR_RETRY : i;
}

static int uart_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
                      const void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)offset; (void)p;
    const char* bytes = (const char*)buf;
    for (int i = 0; i < size; i++) {
        if (bytes[i] == '\n')
            uart_putc('\r');
        uart_putc(bytes[i]);
    }
    return size;
}

static void uart_poll_rx(void) {
    int rx = 0;
    while ((get32(UART_LSR) & UART_LSR_DR) != 0) {
        rx_push((uint8_t)get32(UART_RBR));
        rx++;
    }
    if (rx)
        _rx_wakeup = true;
}

static int uart_loop_step(vdevice_t* dev, void* p) {
    (void)p;
    uart_poll_rx();
    if (_rx_wakeup) {
        vfs_wakeup(dev->mnt_info.node, VFS_EVT_RD);
        _rx_wakeup = false;
    }
    /* Fast line bursts exceed the 8250 FIFO if we idle longer than ~1ms. */
    usleep(500);
    return 0;
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/tty0";
    _mmio_base = mmio_map();
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "e300_uart");
    dev.read = uart_read;
    dev.write = uart_write;
    dev.loop_step = uart_loop_step;

    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}
