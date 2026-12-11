#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/charbuf.h>
#include <ewoksys/mmio.h>
#include <ewoksys/proc.h>
#include <ewoksys/ipc.h>

/* memory mapping for the serial port */
#define UART0 (_mmio_base)
/* serial port register offsets */
#define UART_LSR_OFFSET 0x5
#define UART_THR_OFFSET 0x0 

#define UART_LSR_THRE       0x20    /* Transmit-hold-register empty */
#define UART_LSR_DR       	0x1    	/*Data Ready*/

static charbuf_t *_buffer;
static charbuf_t *_txbuf;
/* Single-context vdevice: loop_step is not threaded, so the IPC handlers
 * and the drain never run concurrently and the rings need no lock. */

/* IPC-context write: stage into the ring and return immediately. When the
 * ring is full (UART slower than producers) drop the overflow and still
 * report the write accepted, exactly like a real tty overflow: writers are
 * NEVER parked on the console, so a stuck host sink cannot pin the IPC
 * service loop. */
static int uart_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        const void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)node;
    (void)offset;
    (void)p;

    for(int i = 0; i < size; i++) {
        char c = ((const char*)buf)[i];
        if(c == '\r')
            c = '\n';
        if(_txbuf->size < _txbuf->buf_size)
            charbuf_push(_txbuf, c, false);
        /* else: drop overflow byte, never block the writer */
    }
    return size;
}

/* Main-loop step: poll RX (the riscv kernel has no PLIC wiring, so no UART
 * interrupt ever fires) and wake parked readers, then drain a bounded TX
 * batch. Without the RX poll + vfs_wakeup a blocking read() parks on
 * VFS_EVT_RD forever after the first VFS_ERR_RETRY and tty0 input dies. */
static int uart_loop_step(vdevice_t* dev, void* p) {
    (void)p;
    int rx = 0;
    while(get8(UART0 + UART_LSR_OFFSET) & UART_LSR_DR) {
        charbuf_push(_buffer, get8(UART0 + UART_THR_OFFSET), true);
        rx++;
    }
    if(rx)
        vfs_wakeup(dev->mnt_info.node, VFS_EVT_RD);

    char batch[64];
    int n = 0;
    while(n < 64 && charbuf_pop(_txbuf, &batch[n]) == 0)
        n++;
    for(int i = 0; i < n; i++) {
        uint32_t spins = 0;
        while((get8(UART0 + UART_LSR_OFFSET) & UART_LSR_THRE) == 0) {
            proc_block_timeout(0, 200);
            if(++spins > 1000)
                break;
        }
        put8(UART0 + UART_THR_OFFSET, batch[i]);
    }
    if(n && _txbuf->size < _txbuf->buf_size)
        vfs_wakeup(dev->mnt_info.node, VFS_EVT_WR);
    if(n == 0 && rx == 0)
        proc_block_timeout(0, 1000);
    return 0;
}

static int uart_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node, 
        void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)offset;
    (void)node;
    (void)p;

    int i;
    for(i = 0; i < size; i++) {
        if(charbuf_pop(_buffer, (char*)buf + i) != 0)
            break;
    }
    return (i == 0) ? VFS_ERR_RETRY : i;
}

static uint32_t uart_check_poll_events(vdevice_t* dev, int fd, int from_pid,
        fsinfo_t* node, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)node;
    (void)p;

    if(!charbuf_is_empty(_buffer))
        return VFS_EVT_RD;
    return 0;
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1]: "/dev/tty1";
    _mmio_base = mmio_map();
    _buffer = charbuf_new(0);
    _txbuf = charbuf_new(65536);

    vdevice_t dev;
    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "virt_uart");
    dev.read = uart_read;
    dev.write = uart_write;
    dev.check_poll_events = uart_check_poll_events;
    dev.loop_step = uart_loop_step;

    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    charbuf_free(_buffer);
    charbuf_free(_txbuf);
    return 0;
}