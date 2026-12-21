#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>

#include <bsp/bsp_eth.h>
#include <ewoksys/ipc.h>
#include <ewoksys/klog.h>
#include <ewoksys/netdev.h>
#include <ewoksys/proc.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vfsc.h>

/* Polled device loop cadence: usleep() is tick-quantized (1024Hz), so
 * 400us lands on the next tick while frames are pending; sparse traffic
 * backs off to the same one-tick ceiling (~0.9ms) instead of the old
 * 10ms sleep that starved bursts. */
#define NET_BUSY_SLEEP_US       400U
#define NET_IDLE_SLEEP_STEP_US  1000U
#define NET_IDLE_SLEEP_MAX_US   900U

static vdevice_t *_net_dev;
static int _rx_ready;
static int _tx_ready;
static uint32_t _idle_sleep_us = NET_IDLE_SLEEP_MAX_US;

static char *net_cmd(vdevice_t *dev, int from_pid, int argc, char **argv, void *p) {
    char *out = malloc(512);
    (void)dev; (void)from_pid; (void)argc; (void)argv; (void)p;
    if(out != NULL)
        bsp_eth_stats(out, 512);
    return out;
}

static int net_read_batch(void *buf, int size) {
    uint8_t *out = (uint8_t *)buf;
    int pos = 0;
    unsigned int frames = 0;
    if(buf == NULL || size <= 0)
        return 0;
    while(frames < NETDEV_RX_BATCH_FRAMES &&
            size - pos >= (int)(2 + NETDEV_FRAME_MAX)) {
        int len = bsp_eth_read(out + pos + 2, (uint32_t)(size - pos - 2));
        if(len <= 0)
            break;
        if(len < 14 || len > (int)NETDEV_FRAME_MAX)
            continue;
        out[pos] = (uint8_t)len;
        out[pos + 1] = (uint8_t)((unsigned int)len >> 8);
        pos += len + 2;
        frames++;
    }
    return pos;
}

static int net_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    int ret;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    bsp_eth_poll();
    if(offset == NETDEV_RX_BATCH_OFFSET)
        ret = net_read_batch(buf, size);
    else
        ret = bsp_eth_read(buf, (uint32_t)size);
    if(ret == 0 && size > 0)
        return VFS_ERR_RETRY;
    return ret;
}

static int net_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        const void *buf, int size, off_t offset, void *p) {
    const uint8_t *in = (const uint8_t *)buf;
    int off = 0;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;

    while(off + 2 <= size) {
        int flen = in[off] | (in[off + 1] << 8);
        if(flen <= 0 || off + 2 + flen > size)
            break;
        if(bsp_eth_write(in + off + 2, (uint32_t)flen) <= 0)
            break;
        off += 2 + flen;
    }
    return off > 0 ? off : VFS_ERR_RETRY;
}

static int net_dcntl(vdevice_t *dev, int from_pid, int cmd, proto_t *in,
        proto_t *ret, void *p) {
    (void)dev; (void)from_pid; (void)in; (void)p;
    if(cmd == 0) {
        uint8_t mac[6];
        if(bsp_eth_read_mac(mac) == 0)
            PF->add(ret, mac, sizeof(mac));
    } else if(cmd == 1) {
        bsp_eth_poll();
        PF->addi(ret, bsp_eth_pending_rx());
    } else if(cmd == NETDEV_RX_BATCH_QUERY) {
        PF->addi(ret, NETDEV_RX_BATCH_V1);
    } else if(cmd == NETDEV_LINK_QUERY) {
        int generation = 0;
        if(bsp_eth_link_query(&generation) == 0)
            PF->addi(ret, generation);
    }
    return 0;
}

static uint32_t net_check_poll_events(vdevice_t *dev, int fd, int from_pid,
        fsinfo_t *info, void *p) {
    uint32_t events = 0;
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    bsp_eth_poll();
    if(bsp_eth_pending_rx() > 0)
        events |= VFS_EVT_RD;
    if(bsp_eth_can_write() > 0)
        events |= VFS_EVT_WR;
    return events;
}

static int net_loop_step(vdevice_t *dev, void *p) {
    int rx_ready;
    int tx_ready;
    int events = 0;
    (void)dev; (void)p;

    ipc_disable();
    bsp_eth_poll();
    rx_ready = bsp_eth_pending_rx() > 0;
    tx_ready = bsp_eth_can_write() > 0;
    if(_net_dev != NULL) {
        if(rx_ready && !_rx_ready)
            events |= VFS_EVT_RD;
        if(tx_ready && !_tx_ready)
            events |= VFS_EVT_WR;
    }
    _rx_ready = rx_ready;
    _tx_ready = tx_ready;
    if(rx_ready || !tx_ready) {
        _idle_sleep_us = NET_BUSY_SLEEP_US;
    } else if(_idle_sleep_us < NET_IDLE_SLEEP_MAX_US) {
        _idle_sleep_us += NET_IDLE_SLEEP_STEP_US;
        if(_idle_sleep_us > NET_IDLE_SLEEP_MAX_US)
            _idle_sleep_us = NET_IDLE_SLEEP_MAX_US;
    }
    ipc_enable();
    if(events != 0)
        vfs_wakeup(_net_dev->mnt_info.node, events);
    usleep(_idle_sleep_us);
    return 0;
}

int main(int argc, char **argv) {
    const char *mnt_point = argc > 1 ? argv[1] : "/dev/eth0";
    vdevice_t dev;

    if(bsp_eth_init() != 0) {
        slog("e300 eth: probe failed, device not started\n");
        return -1;
    }
    memset(&dev, 0, sizeof(dev));
    _net_dev = &dev;
    _tx_ready = bsp_eth_can_write() > 0;
    strcpy(dev.desc, "e300-gem");
    dev.read = net_read;
    dev.write = net_write;
    dev.dev_cntl = net_dcntl;
    dev.cmd = net_cmd;
    dev.check_poll_events = net_check_poll_events;
    dev.loop_step = net_loop_step;
    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
    return 0;
}
