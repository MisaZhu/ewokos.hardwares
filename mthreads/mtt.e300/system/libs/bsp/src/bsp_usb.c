/*
 * bsp_usb.c: M1000 E300 USB host abstraction.
 *
 * Drives the Renesas xHCI controller (1912:0014) on the PCIe3 root
 * complex through the polled xhci.c driver. The controller is found by
 * walking the PCIe3 ECAM window; its 64-bit BAR0 is mapped as device
 * memory and handed to xhci_init().
 */
#include <usb/bsp_usb.h>
#include <bsp/xhci.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>

#define E300_PCIE3_ECAM_PHYS 0x3c000000ULL
#define E300_PCIE3_ECAM_VA   0x64000000ULL
#define E300_PCIE3_ECAM_SIZE 0x04000000u
#define E300_XHCI_BAR_VA     0x6a000000ULL
#define E300_XHCI_BAR_SIZE   0x10000u

#define BSP_USB_NUM_HCS      1
#define BSP_USB_MAX_DEVS     16

struct bsp_usb_dev {
    bool used;
    xhci_dev_t xdev;
};

static xhci_hc_t _hcs[BSP_USB_NUM_HCS];
static bsp_usb_dev_t _devs[BSP_USB_MAX_DEVS];
static uint32_t _hc_dev_count[BSP_USB_NUM_HCS];
static bool _hc_dirty[BSP_USB_NUM_HCS];
static bool _inited = false;

static int hc_index(xhci_hc_t* hc) {
    for (int i = 0; i < BSP_USB_NUM_HCS; ++i) {
        if (&_hcs[i] == hc) {
            return i;
        }
    }
    return -1;
}

static xhci_hc_t* port_to_hc(int port, int* hc_port) {
    for (int i = 0; i < BSP_USB_NUM_HCS; ++i) {
        if (!_hcs[i].present) {
            continue;
        }
        if (port <= (int)_hcs[i].num_ports) {
            if (hc_port != NULL) {
                *hc_port = port;
            }
            return &_hcs[i];
        }
        port -= (int)_hcs[i].num_ports;
    }
    return NULL;
}

static int xhci_port_count(void) {
    int count = 0;
    for (int i = 0; i < BSP_USB_NUM_HCS; ++i) {
        if (_hcs[i].present) {
            count += (int)_hcs[i].num_ports;
        }
    }
    return count;
}

static int speed_to_xhci(int speed) {
    switch (speed) {
    case BSP_USB_SPEED_LOW:
        return XHCI_SPEED_LOW;
    case BSP_USB_SPEED_FULL:
        return XHCI_SPEED_FULL;
    case BSP_USB_SPEED_HIGH:
        return XHCI_SPEED_HIGH;
    case BSP_USB_SPEED_SUPER:
    case BSP_USB_SPEED_SUPER_PLUS:
        return XHCI_SPEED_SUPER;
    default:
        return XHCI_SPEED_FULL;
    }
}

static int speed_from_xhci(int speed) {
    switch (speed) {
    case XHCI_SPEED_LOW:
        return BSP_USB_SPEED_LOW;
    case XHCI_SPEED_HIGH:
        return BSP_USB_SPEED_HIGH;
    case XHCI_SPEED_SUPER:
        return BSP_USB_SPEED_SUPER;
    default:
        return BSP_USB_SPEED_FULL;
    }
}

/* Scan the PCIe3 ECAM window for the Renesas xHCI function and return 0 on
 * success with the 64-bit BAR0 physical address in *bar_out. */
static int xhci_pci_find(uint64_t* bar_out) {
    if (syscall3(SYS_MEM_MAP, E300_PCIE3_ECAM_VA,
            E300_PCIE3_ECAM_PHYS, E300_PCIE3_ECAM_SIZE) !=
            E300_PCIE3_ECAM_VA)
        return -1;
    volatile uint32_t* ecam = (volatile uint32_t*)(uintptr_t)E300_PCIE3_ECAM_VA;
    for (uint32_t bus = 0; bus < 64; bus++) {
        for (uint32_t dev = 0; dev < 32; dev++) {
            for (uint32_t fn = 0; fn < 8; fn++) {
                uint32_t off = (bus << 20) | (dev << 15) | (fn << 12);
                volatile uint32_t* cfg = ecam + off / 4;
                uint32_t id = cfg[0];
                if (id == 0xffffffffu || id == 0)
                    continue;
                uint32_t cls = cfg[2] >> 8;
                if (cls != 0x0c0330u)
                    continue;
                uint32_t cmd = cfg[1] & 0xffffu;
                if ((cmd & 0x6u) != 0x6u)
                    cfg[1] = (cfg[1] & 0xffff0000u) | (cmd | 0x6u);
                uint32_t lo = cfg[4];
                uint64_t bar = lo & ~0xfu;
                if ((lo & 0x6u) == 0x4u)
                    bar |= (uint64_t)cfg[5] << 32;
                if (bar == 0)
                    continue;
                slog("e300 usb: %04x:%04x xhci at pci %u:%u.%u bar=%llx\n",
                        id & 0xffffu, id >> 16, bus, dev, fn,
                        (unsigned long long)bar);
                *bar_out = bar;
                return 0;
            }
        }
    }
    return -1;
}

static int xhci_bring_up(void) {
    uint64_t bar = 0;
    if (xhci_pci_find(&bar) != 0) {
        slog("e300 usb: no xhci on pcie3\n");
        return 0;
    }
    if (syscall3(SYS_MEM_MAP, E300_XHCI_BAR_VA,
            (ewokos_addr_t)bar, E300_XHCI_BAR_SIZE) !=
            E300_XHCI_BAR_VA) {
        slog("e300 usb: xhci bar map failed\n");
        return 0;
    }
    if (xhci_dma_init() != 0) {
        slog("e300 usb: xhci dma init failed\n");
        return 0;
    }
    if (xhci_init(&_hcs[0], 0, E300_XHCI_BAR_VA) != 0) {
        slog("e300 usb: xhci init failed\n");
        return 0;
    }
    int noop = xhci_noop_test(&_hcs[0]);
    slog("e300 usb: xhci noop code=%d\n", noop);
    _hc_dev_count[0] = 0;
    _hc_dirty[0] = false;
    uint32_t connected = 0;
    for (uint32_t p = 1; p <= _hcs[0].num_ports; p++) {
        uint32_t sc = xhci_port_status(&_hcs[0], (int)p);
        if (sc & 1u) {
            connected++;
            slog("e300 usb: port%u connected portsc=%08x speed=%u\n",
                    p, sc, (sc >> 10) & 0xfu);
        }
    }
    slog("e300 usb: xhci ready ports=%u slots=%u connected=%u\n",
            _hcs[0].num_ports, _hcs[0].max_slots, connected);
    return 1;
}

int bsp_usb_init(void) {
    if (_inited)
        return 0;
    _inited = true;
    memset(_devs, 0, sizeof(_devs));
    memset(_hcs, 0, sizeof(_hcs));
    memset(_hc_dev_count, 0, sizeof(_hc_dev_count));
    memset(_hc_dirty, 0, sizeof(_hc_dirty));
    if (xhci_bring_up() == 0)
        slog("e300 usb: no controller, running without usb\n");
    return 0;
}

int bsp_usb_reinit(void) {
    if (!_inited)
        return -1;
    memset(_devs, 0, sizeof(_devs));
    memset(_hc_dev_count, 0, sizeof(_hc_dev_count));
    _hc_dirty[0] = true;
    if (xhci_init(&_hcs[0], 0, E300_XHCI_BAR_VA) != 0)
        return -1;
    return 0;
}

void bsp_usb_poll(void) {
    for (int i = 0; i < BSP_USB_NUM_HCS; ++i) {
        if (_hcs[i].present && (_hc_dev_count[i] > 0 || _hc_dirty[i])) {
            _hc_dirty[i] = false;
            xhci_process_events(&_hcs[i]);
        }
    }
}

void bsp_usb_set_msc_auto_mount(bool enabled) {
    (void)enabled;
}

int bsp_usb_root_port_count(void) {
    return xhci_port_count();
}

bool bsp_usb_root_port_connected(int port) {
    int hc_port = 0;
    xhci_hc_t* hc = port_to_hc(port, &hc_port);
    if (hc == NULL)
        return false;
    return xhci_port_connected(hc, hc_port);
}

int bsp_usb_root_port_reset(int port) {
    int hc_port = 0;
    xhci_hc_t* hc = port_to_hc(port, &hc_port);
    if (hc == NULL)
        return -1;
    int speed = xhci_port_reset(hc, hc_port);
    if (speed < 0)
        return -1;
    return speed_from_xhci(speed);
}

uint32_t bsp_usb_root_port_changes(void) {
    uint32_t changes = 0;
    int shift = 0;
    for (int i = 0; i < BSP_USB_NUM_HCS; ++i) {
        if (!_hcs[i].present)
            continue;
        changes |= xhci_port_take_changes(&_hcs[i]) << shift;
        shift += (int)_hcs[i].num_ports;
    }
    return changes;
}

bsp_usb_dev_t* bsp_usb_device_attach(int root_port, int speed,
        bsp_usb_dev_t* parent_hub, int hub_port) {
    xhci_hc_t* hc = NULL;
    int hc_port = 0;
    if (parent_hub != NULL) {
        hc = parent_hub->xdev.hc;
        hc_port = parent_hub->xdev.root_port;
    } else {
        hc = port_to_hc(root_port, &hc_port);
        if (hc == NULL)
            return NULL;
    }
    bsp_usb_dev_t* dev = NULL;
    for (int i = 0; i < BSP_USB_MAX_DEVS; ++i) {
        if (!_devs[i].used) {
            dev = &_devs[i];
            break;
        }
    }
    if (dev == NULL)
        return NULL;
    memset(dev, 0, sizeof(*dev));
    if (xhci_device_attach(hc, hc_port, speed_to_xhci(speed),
            parent_hub != NULL ? &parent_hub->xdev : NULL, hub_port,
            &dev->xdev) != 0)
        return NULL;
    dev->used = true;
    int idx = hc_index(dev->xdev.hc);
    if (idx >= 0)
        _hc_dev_count[idx]++;
    return dev;
}

void bsp_usb_device_detach(bsp_usb_dev_t* dev) {
    if (dev == NULL || !dev->used)
        return;
    int idx = hc_index(dev->xdev.hc);
    xhci_device_detach(&dev->xdev);
    if (idx >= 0 && _hc_dev_count[idx] > 0) {
        _hc_dev_count[idx]--;
        _hc_dirty[idx] = true;
    }
    memset(dev, 0, sizeof(*dev));
}

int bsp_usb_device_update_mps0(bsp_usb_dev_t* dev, uint8_t mps0) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_update_mps0(&dev->xdev, mps0);
}

int bsp_usb_device_configure_hub(bsp_usb_dev_t* dev, int num_ports) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_configure_hub(&dev->xdev, num_ports);
}

int bsp_usb_control_xfer(bsp_usb_dev_t* dev, const usb_setup_pkt_t* setup,
        void* data, bool dir_in) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_control_xfer(&dev->xdev, setup, data, dir_in);
}

int bsp_usb_int_in_open(bsp_usb_dev_t* dev, uint8_t ep_addr, uint16_t mps,
        uint8_t interval) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_int_in_open(&dev->xdev, ep_addr, mps, interval);
}

int bsp_usb_int_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_int_in_poll(&dev->xdev, ep_addr, buf, size);
}

int bsp_usb_bulk_open(bsp_usb_dev_t* dev, uint8_t ep_addr, uint16_t mps) {
    (void)dev;
    (void)ep_addr;
    (void)mps;
    return -1;
}

int bsp_usb_bulk_xfer(bsp_usb_dev_t* dev, uint8_t ep_addr, void* data,
        int len, bool dir_in) {
    (void)dev;
    (void)ep_addr;
    (void)data;
    (void)len;
    (void)dir_in;
    return -1;
}

int bsp_usb_bulk_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    (void)dev;
    (void)ep_addr;
    (void)buf;
    (void)size;
    return -1;
}

int bsp_usb_bulk_in_xfer(bsp_usb_dev_t* dev, uint8_t ep_addr, void* data,
        int len, uint32_t timeout_ms) {
    (void)dev;
    (void)ep_addr;
    (void)data;
    (void)len;
    (void)timeout_ms;
    return -1;
}

int bsp_usb_ep_clear_halt(bsp_usb_dev_t* dev, uint8_t ep_addr) {
    usb_setup_pkt_t setup;
    if (dev == NULL || !dev->used)
        return -1;
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_EP_OUT;
    setup.bRequest = USB_REQ_CLEAR_FEATURE;
    setup.wValue = USB_FEAT_ENDPOINT_HALT;
    setup.wIndex = ep_addr;
    return bsp_usb_control_xfer(dev, &setup, NULL, false);
}

int bsp_usb_msc_probe(bsp_usb_dev_t* dev, const uint8_t* cfg, int cfg_len) {
    (void)dev;
    (void)cfg;
    (void)cfg_len;
    return -1;
}

void bsp_usb_msc_detach(bsp_usb_dev_t* dev) {
    (void)dev;
}

bool bsp_usb_msc_attached(bsp_usb_dev_t* dev) {
    (void)dev;
    return false;
}

int bsp_usb_msc_cntl(vdevice_t* vdev, int from_pid, int cmd,
        proto_t* in, proto_t* out) {
    (void)vdev;
    (void)from_pid;
    (void)cmd;
    (void)in;
    (void)out;
    return -1;
}

int bsp_usb_bt_probe(bsp_usb_dev_t* dev, uint16_t vid, uint16_t pid,
        const uint8_t* cfg, int cfg_len) {
    (void)dev;
    (void)vid;
    (void)pid;
    (void)cfg;
    (void)cfg_len;
    return -1;
}

void bsp_usb_bt_detach(bsp_usb_dev_t* dev) {
    (void)dev;
}

bool bsp_usb_bt_attached(bsp_usb_dev_t* dev) {
    (void)dev;
    return false;
}

int bsp_usb_bt_cntl(vdevice_t* vdev, int from_pid, int cmd,
        proto_t* in, proto_t* out) {
    (void)vdev;
    (void)from_pid;
    (void)cmd;
    (void)in;
    (void)out;
    return -1;
}
