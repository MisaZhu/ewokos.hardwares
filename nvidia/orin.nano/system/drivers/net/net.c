#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

#include <bsp/bsp_eth.h>
#include <ewoksys/ipc.h>
#include <ewoksys/klog.h>
#include <ewoksys/netdev.h>
#include <ewoksys/proc.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vfsc.h>

static vdevice_t *_net_dev;
static int _rx_ready;
static int _tx_ready;

/* usleep() is quantised to kernel timer ticks: a 1000us request leaves 24us
 * on the sleep counter and therefore always costs two 1024Hz ticks
 * (~1.95ms). At line rate the device queue overflows inside that window, and
 * no VFS wakeup is issued while parked, so the reader's poll() waits the same
 * window out. Reap for a bounded window before parking instead. */
#define NET_IDLE_REAP_POLLS 256
#define NET_IDLE_SLEEP_US    400

static char *net_cmd(vdevice_t *dev, int from_pid, int argc, char **argv, void *p) {
    char *out = malloc(512);
    (void)dev; (void)from_pid; (void)argc; (void)argv; (void)p;
    if (out != NULL)
        bsp_eth_stats(out, 512);
    return out;
}

static int net_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    int ret;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    /* Reap here as well as in the main loop. Otherwise a reader only ever
     * gets whatever the main loop happened to queue before it yielded, which
     * made every read IPC return one or two frames and the two processes
     * ping-pong per frame. The main loop holds ipc_disable() around its own
     * poll, and bsp_eth_poll() refuses to re-enter, so this cannot race. */
    bsp_eth_poll();
    if (offset == NETDEV_RX_BATCH_OFFSET)
        ret = bsp_eth_read_batch(buf, (uint32_t)size);
    else
        ret = bsp_eth_read(buf, (uint32_t)size);
    return ret == 0 && size > 0 ? VFS_ERR_RETRY : ret;
}

static int net_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        const void *buf, int size, off_t offset, void *p) {
    const uint8_t *in = (const uint8_t *)buf;
    int off = 0;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;

    while (off + 2 <= size) {
        int flen = in[off] | (in[off + 1] << 8);
        if (flen <= 0 || off + 2 + flen > size)
            break;
        if (bsp_eth_write(in + off + 2, (uint32_t)flen) <= 0)
            break;
        off += 2 + flen;
    }
    if (off > 0)
        bsp_eth_kick_tx();
    return off > 0 ? off : VFS_ERR_RETRY;
}

static int net_dcntl(vdevice_t *dev, int from_pid, int cmd, proto_t *in,
        proto_t *ret, void *p) {
    (void)dev; (void)from_pid; (void)in; (void)p;
    if (cmd == 0) {
        uint8_t mac[6];
        if (bsp_eth_read_mac(mac) == 0)
            PF->add(ret, mac, sizeof(mac));
    } else if (cmd == 1) {
        bsp_eth_poll();
        PF->addi(ret, bsp_eth_pending_rx());
    } else if (cmd == NETDEV_RX_BATCH_QUERY) {
        PF->addi(ret, NETDEV_RX_BATCH_V1);
    }
    return 0;
}

static uint32_t net_check_poll_events(vdevice_t *dev, int fd, int from_pid,
        fsinfo_t *info, void *p) {
    uint32_t events = 0;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    bsp_eth_poll();
    if (bsp_eth_pending_rx() > 0)
        events |= VFS_EVT_RD;
    if (bsp_eth_can_write() > 0)
        events |= VFS_EVT_WR;
    return events;
}

static int net_loop_step(vdevice_t *dev, void *p) {
    int rx_ready;
    int tx_ready;
    int events = 0;

    (void)dev; (void)p;
    /* Single-task IPC upcalls interrupt and later resume this main context.
     * A read/poll callback must not re-enter the ring/queue halfway through
     * copying a frame or publishing a descriptor. A mutex would deadlock
     * against the suspended main context; defer IPC delivery instead. */
    ipc_disable();
    bsp_eth_poll();
    rx_ready = bsp_eth_pending_rx() > 0;
    tx_ready = bsp_eth_can_write() > 0;
    if (_net_dev != NULL) {
        if (rx_ready && !_rx_ready)
            events |= VFS_EVT_RD;
        if (tx_ready && !_tx_ready)
            events |= VFS_EVT_WR;
    }
    _rx_ready = rx_ready;
    _tx_ready = tx_ready;
    ipc_enable();
    /* Wakeup calls into VFS: allow its callbacks before making that IPC. */
    if (events != 0)
        vfs_wakeup(_net_dev->mnt_info.node, events);
    if (rx_ready) {
        sched_yield();
        return 0;
    }

    /* Frames land in the ring without any callback into this process, so an
     * idle park of a whole timer tick (~1ms at 1024Hz) is long enough for the
     * ring to overflow and delays the reader's wakeup by the same window.
     * Watch the ring for a bounded window first. */
    for (int i = 0; i < NET_IDLE_REAP_POLLS; i++) {
        if (bsp_eth_pending_rx() > 0) {
            _rx_ready = 1;
            vfs_wakeup(_net_dev->mnt_info.node, VFS_EVT_RD);
            sched_yield();
            return 0;
        }
    }
    usleep(NET_IDLE_SLEEP_US);
    return 0;
}

int main(int argc, char **argv) {
    const char *mnt_point = argc > 1 ? argv[1] : "/dev/eth0";
    vdevice_t dev;

    if (bsp_eth_init() != 0) {
        slog("orin eth: probe failed, device not started\n");
        return -1;
    }
    memset(&dev, 0, sizeof(dev));
    _net_dev = &dev;
    _tx_ready = bsp_eth_can_write() > 0;
    strcpy(dev.desc, "rtl8168-pcie");
    dev.read = net_read;
    dev.write = net_write;
    dev.dev_cntl = net_dcntl;
    dev.cmd = net_cmd;
    dev.check_poll_events = net_check_poll_events;
    dev.loop_step = net_loop_step;
    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}
