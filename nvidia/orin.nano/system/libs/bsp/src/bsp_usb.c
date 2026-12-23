/* Tegra234 XUSB host glue for the Orin Nano devkit.
 *
 * bsp_xusb.c powers the XUSB block via BPMP and brings USB2/USB3 host PHYs
 * up (onboard hub on USB2-1/USB3-0 -> USB-A ports).  This layer takes the
 * xHCI register file over with HCRST and reuses the shared EwokOS USB
 * enumeration, HID, hub and mass-storage policy.  Polled: no IRQ
 * registration yet.
 */
#include <usb/bsp_usb.h>
#include <bsp/bsp_xusb.h>
#include <bsp/xhci.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/vfs.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/usbmsc.h>
#include <ewoksys/dma.h>
#include <ewoksys/sys.h>

#define BSP_USB_MAX_DEVS 16

struct bsp_usb_dev {
    bool used;
    xhci_dev_t xdev;
};

static bsp_usb_dev_t _devs[BSP_USB_MAX_DEVS];
static xhci_hc_t _xhc;
static bool _inited = false;
static bool _dirty = false;
static uint32_t _dev_count = 0;

/* Root ports that are not routed on this board can latch CSC and even read
 * back CCS=1 with nothing attached (seen on port 6): the scan then resets and
 * retries forever and floods the console.  Quarantine a port after repeated
 * attach failures and only re-probe it every BSP_USB_QUARANTINE_MS, so a real
 * device plugged in later is still enumerated. */
#define BSP_USB_PORT_FAIL_LIMIT 3
#define BSP_USB_QUARANTINE_MS   30000
#define BSP_USB_QUARANTINE_MAX_MS 600000

static uint8_t  _port_fails[XHCI_MAX_PORTS + 1];
static bool     _port_muted[XHCI_MAX_PORTS + 1];
static bool     _port_bad[XHCI_MAX_PORTS + 1];
static uint32_t _port_backoff_ms[XHCI_MAX_PORTS + 1];
static uint64_t _port_next_probe_ms[XHCI_MAX_PORTS + 1];

static uint64_t usb_now_ms(void) {
    return kernel_tic_ms(0);
}

/* true while the port stays muted; clears itself once the re-probe is due. */
static bool port_muted(int port) {
    if (port < 1 || port > XHCI_MAX_PORTS || !_port_muted[port])
        return false;
    if (usb_now_ms() < _port_next_probe_ms[port])
        return true;
    _port_muted[port] = false;
    _port_fails[port] = 0;
    return false;
}

/* A port that never brings a device up is not routed on this board.  Once it
 * proved that, a single failed re-probe quarantines it again and the backoff
 * doubles, so the console stays usable and no enumeration failure escalates
 * to a controller re-init that would tear down the working devices. */
static void port_note_failure(int port) {
    if (port < 1 || port > XHCI_MAX_PORTS)
        return;
    if (!_port_bad[port]) {
        if (++_port_fails[port] < BSP_USB_PORT_FAIL_LIMIT)
            return;
        _port_bad[port] = true;
    }
    if (_port_muted[port])
        return;
    uint32_t backoff = _port_backoff_ms[port];
    if (backoff == 0)
        backoff = BSP_USB_QUARANTINE_MS;
    else if (backoff < BSP_USB_QUARANTINE_MAX_MS)
        backoff *= 2;
    _port_backoff_ms[port] = backoff;
    _port_muted[port] = true;
    _port_next_probe_ms[port] = usb_now_ms() + backoff;
    klog("bsp_usb: port %d quarantined (unrouted port?), re-probing every %d ms\n",
            port, backoff);
}

static void port_note_success(int port) {
    if (port < 1 || port > XHCI_MAX_PORTS)
        return;
    _port_fails[port] = 0;
    _port_muted[port] = false;
    _port_bad[port] = false;
    _port_backoff_ms[port] = 0;
}

/* One-shot dump of every root port's PORTSC.  Tegra234 exposes USB3 root
 * ports first (1..4) and USB2 next (5..8); all four USB2 and USB3 pads are
 * routed by bsp_xusb.  PORTSC: bit0 CCS, bit1 PED, bits 13:10 port speed. */
static bool _ports_dumped = false;
static void dump_root_ports(void) {
    if (_ports_dumped)
        return;
    _ports_dumped = true;
    for (int p = 1; p <= (int)_xhc.num_ports; p++) {
        uint32_t sc = xhci_port_status(&_xhc, p);
        klog("bsp_usb: port %d portsc=%08x ccs=%d ped=%d speed=%u\n",
                p, sc, (int)(sc & 1u), (int)((sc >> 1) & 1u),
                (unsigned)((sc >> 10) & 0xfu));
    }
}

typedef struct {
    bool ready;
    bool claimed;
    bool transport_failed;
    bsp_usb_dev_t* dev;
    uint8_t iface_num;
    uint8_t lun;
    uint8_t ep_in;
    uint8_t ep_out;
    uint16_t mps_in;
    uint16_t mps_out;
    uint32_t tag;
    uint32_t sector_count;
    uint32_t sector_size;
    int child_pid;
    bool dma;
} usb_msc_t;

static usb_msc_t _msc;
static bool _msc_mount_pending = false;
static bool _msc_auto_mount = true;
static void msc_mount_spawn(void);

static int speed_to_xhci(int speed) {
    switch (speed) {
    case BSP_USB_SPEED_LOW:
        return XHCI_SPEED_LOW;
    case BSP_USB_SPEED_HIGH:
        return XHCI_SPEED_HIGH;
    case BSP_USB_SPEED_SUPER:
        return XHCI_SPEED_SUPER;
    case BSP_USB_SPEED_SUPER_PLUS:
        return XHCI_SPEED_SUPER_PLUS;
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
    case XHCI_SPEED_SUPER_PLUS:
        return BSP_USB_SPEED_SUPER_PLUS;
    default:
        return BSP_USB_SPEED_FULL;
    }
}

static int xhci_start(void) {
    ewokos_addr_t cap = bsp_xusb_init();
    if (cap == 0) {
        klog("bsp_usb: xusb controller bring-up failed\n");
        return -1;
    }
    if (xhci_init(&_xhc, 0, cap) != 0) {
        klog("bsp_usb: xhci init failed\n");
        return -1;
    }
    _dirty = true;
    klog("bsp_usb: xhci up root ports=%u\n", _xhc.num_ports);
    return 0;
}

/* ---- init / poll ---- */

int bsp_usb_init(void) {
    if (_inited)
        return 0;
    _inited = true;
    memset(_devs, 0, sizeof(_devs));
    memset(&_xhc, 0, sizeof(_xhc));
    if (xhci_dma_init() != 0) {
        klog("bsp_usb: xhci dma init failed\n");
        return 0;
    }
    xhci_start(); /* degrades to no controller, never fails */
    klog("bsp_usb: init ready root_ports=%d\n", bsp_usb_root_port_count());
    return 0;
}

int bsp_usb_reinit(void) {
    if (!_xhc.present)
        return -1;
    if (_msc.claimed && _msc.ready) {
        klog("bsp_usb: xhci reinit skipped while MSC is active\n");
        return -1;
    }
    if (_msc.child_pid > 0)
        dev_cntl_by_pid(_msc.child_pid, USBFS_CMD_QUIT, NULL, NULL);
    extern void bsp_usb_uvc_reinit(void);
    bsp_usb_uvc_reinit();
    memset(_devs, 0, sizeof(_devs));
    memset(&_msc, 0, sizeof(_msc));
    _msc_mount_pending = false;
    _dev_count = 0;
    memset(&_xhc, 0, sizeof(_xhc));
    return xhci_start();
}

void bsp_usb_poll(void) {
    if (_msc_mount_pending && _msc_auto_mount) {
        _msc_mount_pending = false;
        msc_mount_spawn();
    }
    if (_xhc.present && (_dev_count > 0 || _dirty)) {
        _dirty = false;
        xhci_process_events(&_xhc);
    }
}

/* ---- root ports ---- */

int bsp_usb_root_port_count(void) {
    return _xhc.present ? (int)_xhc.num_ports : 0;
}

bool bsp_usb_root_port_connected(int port) {
    if (!_xhc.present || port < 1 || port > (int)_xhc.num_ports)
        return false;
    /* A quarantined port keeps latching CCS even though nothing is routed to
     * it; the scan must not reset or attach it, or every pass reports an
     * enumeration failure and escalates to a controller re-init. */
    if (port_muted(port))
        return false;
    return xhci_port_connected(&_xhc, port);
}

uint32_t bsp_usb_root_port_changes(void) {
    if (!_xhc.present)
        return 0;
    dump_root_ports();
    uint32_t changes = xhci_port_take_changes(&_xhc);
    for (int p = 1; p <= (int)_xhc.num_ports; p++) {
        if ((changes & (1u << (p - 1))) && port_muted(p))
            changes &= ~(1u << (p - 1));
    }
    return changes;
}

int bsp_usb_root_port_reset(int port) {
    if (!_xhc.present || port < 1 || port > (int)_xhc.num_ports)
        return -1;
    int speed = xhci_port_reset(&_xhc, port);
    if (speed < 0) {
        port_note_failure(port);
        klog("bsp_usb: root port=%d reset failed\n", port);
        return -1;
    }
    klog("bsp_usb: root port=%d reset speed=%d\n", port,
            speed_from_xhci(speed));
    return speed_from_xhci(speed);
}

/* ---- device lifecycle ---- */

bsp_usb_dev_t* bsp_usb_device_attach(int root_port, int speed,
        bsp_usb_dev_t* parent_hub, int hub_port) {
    if (!_xhc.present)
        return NULL;
    bsp_usb_dev_t* dev = NULL;
    for (int i = 0; i < BSP_USB_MAX_DEVS; ++i) {
        if (!_devs[i].used) {
            dev = &_devs[i];
            break;
        }
    }
    if (dev == NULL)
        return NULL;

    /* a device behind a hub belongs to the controller owning the hub */
    int hc_port = parent_hub != NULL ? parent_hub->xdev.root_port : root_port;
    memset(dev, 0, sizeof(*dev));
    if (xhci_device_attach(&_xhc, hc_port, speed_to_xhci(speed),
            parent_hub != NULL ? &parent_hub->xdev : NULL, hub_port,
            &dev->xdev) != 0) {
        /* A child failure is isolated to the hub port; quarantining the
         * root port here would tear down a working hub and all siblings. */
        if (parent_hub == NULL)
            port_note_failure(root_port);
        klog("bsp_usb: xhci attach failed port=%d speed=%d\n",
                root_port, speed);
        return NULL;
    }
    port_note_success(root_port);
    dev->used = true;
    _dev_count++;
    klog("bsp_usb: attached port=%d slot=%u speed=%d\n",
            root_port, dev->xdev.slot_id, speed);
    return dev;
}

void bsp_usb_device_detach(bsp_usb_dev_t* dev) {
    if (dev == NULL || !dev->used)
        return;
    xhci_device_detach(&dev->xdev);
    if (_dev_count > 0)
        _dev_count--;
    _dirty = true; /* teardown commands post events */
    memset(dev, 0, sizeof(*dev));
}

int bsp_usb_device_update_mps0(bsp_usb_dev_t* dev, uint8_t mps0) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_update_mps0(&dev->xdev, mps0);
}

int bsp_usb_device_configure_hub(bsp_usb_dev_t* dev, int num_ports) {
    uint8_t ttt = 0;
    bool multi_tt = false;
    usb_device_desc_t dd;
    uint8_t hub_desc[9];
    usb_setup_pkt_t setup;

    if (dev == NULL || !dev->used)
        return -1;
    if (speed_from_xhci(dev->xdev.speed) >= BSP_USB_SPEED_SUPER) {
        /* SuperSpeed hubs have no TT; their hub descriptor is 0x2A/12
         * (already fetched by usbhostd) and must not be queried as 0x29. */
        return xhci_configure_hub(&dev->xdev, num_ports, 0, false);
    }
    memset(&dd, 0, sizeof(dd));
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_IN;
    setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    setup.wValue = (uint16_t)(USB_DESC_DEVICE << 8);
    setup.wLength = sizeof(dd);
    if (bsp_usb_control_xfer(dev, &setup, &dd, true) >=
            (int)sizeof(dd)) {
        multi_tt = dd.bDeviceProtocol == 2;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_CLASS_DEV_IN;
    setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    setup.wValue = (uint16_t)(USB_DESC_HUB << 8);
    setup.wLength = sizeof(hub_desc);
    if (bsp_usb_control_xfer(dev, &setup, hub_desc, true) >=
            (int)sizeof(hub_desc)) {
        uint16_t ch = (uint16_t)hub_desc[3] |
                ((uint16_t)hub_desc[4] << 8);
        ttt = (uint8_t)((ch & 0x60u) >> 5);
    }
    return xhci_configure_hub(&dev->xdev, num_ports, ttt, multi_tt);
}

/* BSP_USB_SPEED_* of an attached device, -1 when gone */
int bsp_usb_device_speed(bsp_usb_dev_t* dev) {
    if (dev == NULL || !dev->used)
        return -1;
    return speed_from_xhci(dev->xdev.speed);
}

/* ---- transfers ---- */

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
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_bulk_open(&dev->xdev, ep_addr, mps);
}

int bsp_usb_bulk_xfer(bsp_usb_dev_t* dev, uint8_t ep_addr, void* data,
        int len, bool dir_in) {
    if (dev == NULL || !dev->used || len <= 0)
        return -1;
    return xhci_bulk_xfer(&dev->xdev, ep_addr, data, (uint32_t)len,
            dir_in, 2000u);
}

int bsp_usb_bulk_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_int_in_poll(&dev->xdev, ep_addr, buf, size);
}

void bsp_usb_set_yield_hook(void (*fn)(void)) {
    xhci_set_yield_hook(fn);
}

/* ---- isochronous IN (UVC video) ---- */

int bsp_usb_isoc_in_open(bsp_usb_dev_t* dev, uint8_t ep_addr, uint16_t mps,
        uint8_t interval) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_isoc_in_open(&dev->xdev, ep_addr, mps, interval);
}

int bsp_usb_isoc_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    if (dev == NULL || !dev->used)
        return -1;
    return xhci_isoc_in_poll(&dev->xdev, ep_addr, buf, size);
}

void bsp_usb_isoc_in_close(bsp_usb_dev_t* dev, uint8_t ep_addr) {
    if (dev == NULL || !dev->used)
        return;
    xhci_isoc_in_close(&dev->xdev, ep_addr);
}

int bsp_usb_ep_clear_halt(bsp_usb_dev_t* dev, uint8_t ep_addr) {
    if (dev == NULL || !dev->used)
        return -1;
    usb_setup_pkt_t setup;
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_EP_OUT;
    setup.bRequest = USB_REQ_CLEAR_FEATURE;
    setup.wValue = USB_FEAT_ENDPOINT_HALT;
    setup.wIndex = ep_addr;
    return bsp_usb_control_xfer(dev, &setup, NULL, false);
}

/* ---------------- mass storage (bulk-only transport) ---------------- */

#define MSC_BULK_TIMEOUT_MS 800u
#define MSC_CBW_TIMEOUT_MS 500u
/* Device-safe SCSI phases: 256KB READ10 works on this USB2 class; larger
 * WRITE10 phases (>=64KB) wedge the bridge, so writes stay at 32KB.
 * The USBMSC control API batches multiple device phases per IPC request.
 * Limits are in bytes so devices with 2K/4K logical sectors use the same
 * transfer sizes. */
#define MSC_READ_STEP_BYTES   (512u * USB_MSC_SECTOR_SIZE)
#define MSC_WRITE_STEP_BYTES  (64u * USB_MSC_SECTOR_SIZE)
#define MSC_MAX_READ_BYTES    (2048u * USB_MSC_SECTOR_SIZE)
#define MSC_MAX_WRITE_BYTES   (1024u * USB_MSC_SECTOR_SIZE)
#define MSC_DMA_ALIGN 65536u
static uint8_t _msc_io_buf[MSC_READ_STEP_BYTES];
static uint8_t* _msc_dma;
static uint64_t _msc_dma_phy;

static bool msc_dma_init(void) {
    if (_msc_dma != NULL)
        return true;
    ewokos_addr_t raw = dma_alloc_cached(
            MSC_READ_STEP_BYTES + MSC_DMA_ALIGN);
    if (raw == 0)
        return false;
    uint64_t phy = dma_phy_addr(raw);
    if (phy == 0)
        return false;
    uint32_t pad = (uint32_t)((MSC_DMA_ALIGN - (phy & (MSC_DMA_ALIGN - 1u)))
            & (MSC_DMA_ALIGN - 1u));
    _msc_dma = (uint8_t*)(uintptr_t)raw + pad;
    _msc_dma_phy = phy + pad;
    return true;
}

void bsp_usb_set_msc_auto_mount(bool enabled) {
    _msc_auto_mount = enabled;
    if (!enabled)
        _msc_mount_pending = false;
    else if (_msc.ready && _msc.child_pid <= 0)
        _msc_mount_pending = true;
}

static inline uint32_t be32(const void* p) {
    const uint8_t* b = (const uint8_t*)p;
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
            ((uint32_t)b[2] << 8) | (uint32_t)b[3];
}

static inline void put_be32(void* p, uint32_t v) {
    uint8_t* b = (uint8_t*)p;
    b[0] = (uint8_t)(v >> 24);
    b[1] = (uint8_t)(v >> 16);
    b[2] = (uint8_t)(v >> 8);
    b[3] = (uint8_t)v;
}

static int msc_bulk_xfer(bool dir_in, uint8_t ep_addr, void* data,
        uint32_t len, uint32_t timeout_ms) {
    return xhci_bulk_xfer(&_msc.dev->xdev, ep_addr, data, len,
            dir_in, timeout_ms);
}

static bool msc_link_present(void) {
    if (!_msc.claimed || _msc.dev == NULL || !_msc.dev->used)
        return false;
    return xhci_port_connected(_msc.dev->xdev.hc, _msc.dev->xdev.root_port);
}

static void msc_recover(void) {
    usb_setup_pkt_t setup;

    if (!msc_link_present()) {
        _msc.transport_failed = true;
        _msc.ready = false;
        return;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_CLASS_IFACE_OUT;
    setup.bRequest = 0xFF; /* bulk-only mass storage reset */
    setup.wIndex = _msc.iface_num;
    int reset_ret = bsp_usb_control_xfer(_msc.dev, &setup, NULL, false);

    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_EP_OUT;
    setup.bRequest = USB_REQ_CLEAR_FEATURE;
    setup.wValue = USB_FEAT_ENDPOINT_HALT;
    setup.wIndex = _msc.ep_in;
    int in_ret = bsp_usb_control_xfer(_msc.dev, &setup, NULL, false);
    setup.wIndex = _msc.ep_out;
    int out_ret = bsp_usb_control_xfer(_msc.dev, &setup, NULL, false);

    if (reset_ret != 0 || in_ret != 0 || out_ret != 0) {
        klog("bsp_usb: msc recovery reset=%d clear_in=%d clear_out=%d\n",
                reset_ret, in_ret, out_ret);
        _msc.transport_failed = true;
        _msc.ready = false;
    }
}

static usbmsc_stats_t _msc_stats;
static uint32_t _msc_depth;

static int usb_msc_command(const uint8_t* cdb, uint8_t cdb_len, bool dir_in,
        void* data, uint64_t data_phys, uint32_t data_len) {
    usb_cbw_t cbw;
    usb_csw_t csw;
    uint32_t tag;
    int ret = -1;
    const uint32_t lba = (cdb_len >= 10) ? be32(cdb + 2) : 0;
    const uint32_t blocks = (cdb_len >= 10) ?
            (((uint32_t)cdb[7] << 8) | cdb[8]) : 0;

    if (!_msc.claimed || _msc.transport_failed || _msc.dev == NULL ||
            cdb_len > 16 || (data_len > 0 && data == NULL))
        return -1;

    uint64_t start = 0, end = 0;
    kernel_tic_nsec(&start);
    _msc_stats.commands++;
    _msc_stats.bytes += data_len;
    if (++_msc_depth > _msc_stats.max_depth)
        _msc_stats.max_depth = _msc_depth;
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (_msc.transport_failed || !msc_link_present()) {
            _msc.transport_failed = true;
            _msc.ready = false;
            goto out;
        }
        tag = ++_msc.tag;
        if (tag == 0)
            tag = ++_msc.tag;
        memset(&cbw, 0, sizeof(cbw));
        cbw.dCBWSignature = USB_MSC_CBW_SIG;
        cbw.dCBWTag = tag;
        cbw.dCBWDataTransferLength = data_len;
        cbw.bmCBWFlags = dir_in ? 0x80u : 0x00u;
        cbw.bCBWLUN = _msc.lun;
        cbw.bCBWCBLength = cdb_len;
        memcpy(cbw.CBWCB, cdb, cdb_len);

        if (msc_bulk_xfer(false, _msc.ep_out, &cbw, sizeof(cbw),
                MSC_CBW_TIMEOUT_MS) != (int)sizeof(cbw)) {
            klog("bsp_usb: msc op=%02x lba=%u len=%u cbw out failed\n",
                    cdb[0], lba, data_len);
            if (!msc_link_present()) {
                _msc.transport_failed = true;
                _msc.ready = false;
                goto out;
            }
            msc_recover();
            continue;
        }
        if (data_len > 0) {
            int xret;
            if (data_phys != 0)
                xret = xhci_bulk_xfer_dma(&_msc.dev->xdev,
                        dir_in ? _msc.ep_in : _msc.ep_out,
                        data, data_phys, data_len, dir_in, MSC_BULK_TIMEOUT_MS);
            else
                xret = msc_bulk_xfer(dir_in,
                        dir_in ? _msc.ep_in : _msc.ep_out,
                        data, data_len, MSC_BULK_TIMEOUT_MS);
            if (xret != (int)data_len) {
                klog("bsp_usb: msc op=%02x lba=%u blocks=%u data %s failed got=%d\n",
                        cdb[0], lba, blocks, dir_in ? "in" : "out", xret);
                if (!msc_link_present()) {
                    _msc.transport_failed = true;
                    _msc.ready = false;
                    goto out;
                }
                msc_recover();
                continue;
            }
        }
        if (msc_bulk_xfer(true, _msc.ep_in, &csw, sizeof(csw),
                MSC_BULK_TIMEOUT_MS) != (int)sizeof(csw)) {
            klog("bsp_usb: msc op=%02x lba=%u csw in failed\n", cdb[0], lba);
            if (!msc_link_present()) {
                _msc.transport_failed = true;
                _msc.ready = false;
                goto out;
            }
            msc_recover();
            continue;
        }
        if (csw.dCSWSignature != USB_MSC_CSW_SIG || csw.dCSWTag != tag) {
            klog("bsp_usb: msc op=%02x bad csw sig=%08x tag=%u want=%u\n",
                    cdb[0], csw.dCSWSignature, csw.dCSWTag, tag);
            if (!msc_link_present()) {
                _msc.transport_failed = true;
                _msc.ready = false;
                goto out;
            }
            msc_recover();
            continue;
        }
        if (csw.bCSWStatus != 0) {
            klog("bsp_usb: msc op=%02x lba=%u status=%u residue=%u\n",
                    cdb[0], lba, csw.bCSWStatus, csw.dCSWDataResidue);
            ret = -1;
            goto out;
        }
        ret = 0;
        goto out;
    }

out:
    kernel_tic_nsec(&end);
    _msc_stats.service_us += (uint32_t)((end - start) / 1000);
    _msc_stats.errors += ret != 0;
    _msc_depth--;
    return ret;
}

static int usb_msc_test_unit_ready(void) {
    uint8_t cdb[6];
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_TEST_UNIT_READY;
    return usb_msc_command(cdb, 6, false, NULL, 0, 0);
}

static int msc_attach(bsp_usb_dev_t* dev, uint8_t iface_num,
        uint8_t ep_in, uint8_t ep_out, uint16_t mps_in, uint16_t mps_out) {
    uint8_t inquiry[36];
    uint8_t capacity[8];
    uint8_t cdb[10];

    memset(&_msc, 0, sizeof(_msc));
    _msc.claimed = true;
    _msc.dev = dev;
    _msc.iface_num = iface_num;
    _msc.ep_in = ep_in;
    _msc.ep_out = ep_out;
    _msc.mps_in = mps_in == 0 ? 64 : mps_in;
    _msc.mps_out = mps_out == 0 ? 64 : mps_out;
    _msc.tag = 1;

    if (bsp_usb_bulk_open(dev, ep_in, _msc.mps_in) != 0 ||
            bsp_usb_bulk_open(dev, ep_out, _msc.mps_out) != 0) {
        klog("bsp_usb: msc endpoint setup failed in=%02x out=%02x\n",
                ep_in, ep_out);
        memset(&_msc, 0, sizeof(_msc));
        return -1;
    }
    _msc.dma = msc_dma_init();

    /* Multi-LUN devices (e.g. phones with a virtual CD at LUN0) expose
     * their usable storage on another LUN; probe every LUN and pick the
     * largest capacity with a supported logical sector size. */
    usb_setup_pkt_t setup;
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_CLASS_IFACE_IN;
    setup.bRequest = USB_MSC_REQ_GET_MAX_LUN;
    setup.wIndex = iface_num;
    setup.wLength = 1;
    uint8_t max_lun = 0;
    if (bsp_usb_control_xfer(dev, &setup, &max_lun, true) < 0)
        max_lun = 0;
    if (max_lun > 15)
        max_lun = 15;

    uint8_t best_lun = 0;
    uint32_t best_count = 0;
    uint32_t best_size = 0;
    for (uint32_t lun = 0; lun <= max_lun; ++lun) {
        _msc.lun = (uint8_t)lun;
        memset(cdb, 0, sizeof(cdb));
        cdb[0] = SCSI_OPCODE_INQUIRY;
        cdb[4] = sizeof(inquiry);
        memset(inquiry, 0, sizeof(inquiry));
        if (usb_msc_command(cdb, 6, true, inquiry, 0, sizeof(inquiry)) != 0) {
            klog("bsp_usb: msc lun=%u inquiry_failed\n", lun);
            continue;
        }
        int ready = -1;
        for (int i = 0; i < 20; ++i) {
            ready = usb_msc_test_unit_ready();
            if (ready == 0)
                break;
            usleep(100000);
        }
        if (ready != 0) {
            klog("bsp_usb: msc lun=%u not_ready\n", lun);
            continue;
        }
        memset(cdb, 0, sizeof(cdb));
        cdb[0] = SCSI_OPCODE_READ_CAPACITY10;
        memset(capacity, 0, sizeof(capacity));
        if (usb_msc_command(cdb, 10, true, capacity, 0, sizeof(capacity)) != 0) {
            klog("bsp_usb: msc lun=%u read_capacity_failed\n", lun);
            continue;
        }
        uint32_t count = be32(capacity) + 1u;
        uint32_t size = be32(capacity + 4);
        if (size < USB_MSC_SECTOR_SIZE || size > 4096u ||
                (size & (size - 1u)) != 0) {
            klog("bsp_usb: msc lun=%u unsupported_sector_size=%u\n",
                    lun, size);
            continue;
        }
        if (count > best_count) {
            best_count = count;
            best_size = size;
            best_lun = (uint8_t)lun;
        }
    }
    if (best_count == 0) {
        klog("bsp_usb: msc no usable lun\n");
        memset(&_msc, 0, sizeof(_msc));
        return -1;
    }
    _msc.lun = best_lun;
    _msc.sector_count = best_count;
    _msc.sector_size = best_size;
    _msc.ready = true;
    klog("bsp_usb: msc ready lun=%u sectors=%u size=%u\n",
            _msc.lun, _msc.sector_count, _msc.sector_size);
    _msc_mount_pending = true;
    return 0;
}

static void msc_mount_spawn(void) {
    fsinfo_t mnt_info;
    if (vfs_get_by_name("/mnt/udisk0", &mnt_info) == 0) {
        klog("bsp_usb: msc mount busy, /mnt/udisk0 still mounted\n");
        return;
    }
    int pid = fork();
    if (pid == 0) {
        proc_detach();
        if (proc_exec("/drivers/orin.nano/usbfat32fsd -u /dev/usb0 /mnt/udisk0") != 0)
            exit(-1);
    }
    else if (pid > 0) {
        _msc.child_pid = pid;
    }
    else {
        klog("bsp_usb: msc mount_fork_failed\n");
    }
}

int bsp_usb_msc_probe(bsp_usb_dev_t* dev, const uint8_t* cfg, int cfg_len) {
    const usb_iface_desc_t* msc_iface = NULL;
    const usb_iface_desc_t* cur_iface = NULL;
    bool in_msc = false;
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t mps_in = 0, mps_out = 0;

    if (dev == NULL || cfg == NULL || _msc.claimed || _msc.ready)
        return -1;

    for (int off = 0; off + 2 <= cfg_len; ) {
        uint8_t len = cfg[off];
        uint8_t type = cfg[off + 1];
        if (len < 2 || off + len > cfg_len)
            break;
        if (type == USB_DESC_INTERFACE && len >= sizeof(usb_iface_desc_t)) {
            cur_iface = (const usb_iface_desc_t*)(cfg + off);
            in_msc = cur_iface->bInterfaceClass == USB_CLASS_MSC &&
                    cur_iface->bInterfaceProtocol == USB_MSC_PROTO_BBB &&
                    (cur_iface->bInterfaceSubClass == USB_MSC_SUBCLASS_SCSI ||
                     cur_iface->bInterfaceSubClass == USB_MSC_SUBCLASS_UFI);
            /* Keep the first BOT interface even when a later UAS interface
             * (subclass 6 / protocol 0x62) appears in the same config; UAS
             * capable USB3 drives commonly expose both. */
            if (in_msc && msc_iface == NULL) {
                msc_iface = cur_iface;
                ep_in = 0;
                ep_out = 0;
            }
        }
        else if (type == USB_DESC_ENDPOINT && in_msc &&
                msc_iface == cur_iface &&
                len >= sizeof(usb_ep_desc_t)) {
            const usb_ep_desc_t* ep = (const usb_ep_desc_t*)(cfg + off);
            if ((ep->bmAttributes & 0x3u) == USB_ENDPOINT_XFER_BULK) {
                if ((ep->bEndpointAddress & USB_ENDPOINT_IN) != 0) {
                    ep_in = ep->bEndpointAddress;
                    mps_in = (uint16_t)(ep->wMaxPacketSize & 0x07FFu);
                }
                else {
                    ep_out = ep->bEndpointAddress;
                    mps_out = (uint16_t)(ep->wMaxPacketSize & 0x07FFu);
                }
            }
        }
        off += len;
    }

    if (msc_iface == NULL || ep_in == 0 || ep_out == 0)
        return -1;
    return msc_attach(dev, msc_iface->bInterfaceNumber,
            ep_in, ep_out, mps_in, mps_out);
}

void bsp_usb_msc_detach(bsp_usb_dev_t* dev) {
    if (!_msc.claimed || _msc.dev != dev)
        return;
    _msc_mount_pending = false;
    if (_msc.child_pid > 0)
        dev_cntl_by_pid(_msc.child_pid, USBFS_CMD_QUIT, NULL, NULL);
    memset(&_msc, 0, sizeof(_msc));
}

bool bsp_usb_msc_attached(bsp_usb_dev_t* dev) {
    return _msc.claimed && _msc.dev == dev;
}

static uint32_t msc_sector_size(void) {
    return _msc.sector_size ? _msc.sector_size : USB_MSC_SECTOR_SIZE;
}

static int usb_msc_read_sectors(uint32_t sector, uint32_t count, proto_t* out) {
    uint8_t cdb[10];
    uint32_t ss = msc_sector_size();
    uint32_t max_count = MSC_MAX_READ_BYTES / ss;
    uint32_t step = MSC_READ_STEP_BYTES / ss;
    uint8_t* buf = _msc.dma ? _msc_dma : _msc_io_buf;
    uint64_t phy = _msc.dma ? _msc_dma_phy : 0;

    if (count == 0 || count > max_count)
        return -1;
    uint32_t len = count * ss;
    /* One contiguous data factor with a preallocated reply buffer;
     * the inner SCSI phases stream directly into it. */
    PF->reserve(out, len + 4);
    if (out->data == NULL || out->total_size < len + 4)
        return -1;
    uint32_t item = len;
    memcpy(out->data, &item, 4);
    uint8_t* dst = (uint8_t*)out->data + 4;
    uint32_t left = count;
    while (left > 0) {
        uint32_t n = left > step ? step : left;
        uint32_t blen = n * ss;
        memset(cdb, 0, sizeof(cdb));
        cdb[0] = SCSI_OPCODE_READ10;
        put_be32(cdb + 2, sector);
        cdb[7] = (uint8_t)(n >> 8);
        cdb[8] = (uint8_t)(n & 0xFFu);
        if (usb_msc_command(cdb, 10, true, buf, phy, blen) != 0)
            return -1;
        if (_msc.dma)
            sys_cache_op(buf, blen, SYS_CACHE_OP_INVAL);
        memcpy(dst, buf, blen);
        dst += blen;
        sector += n;
        left -= n;
    }
    out->size = 4 + len;
    out->offset = 0;
    return 0;
}

static int usb_msc_write_sectors(uint32_t sector, uint32_t count,
        const void* data, int32_t data_len) {
    uint8_t cdb[10];
    const uint8_t* p = (const uint8_t*)data;
    uint32_t ss = msc_sector_size();
    uint32_t max_count = MSC_MAX_WRITE_BYTES / ss;
    uint32_t step = MSC_WRITE_STEP_BYTES / ss;

    if (count == 0 || count > max_count ||
            (uint32_t)data_len < count * ss)
        return -1;
    while (count > 0) {
        uint32_t n = count > step ? step : count;
        uint32_t blen = n * ss;
        memset(cdb, 0, sizeof(cdb));
        cdb[0] = SCSI_OPCODE_WRITE10;
        put_be32(cdb + 2, sector);
        cdb[7] = (uint8_t)(n >> 8);
        cdb[8] = (uint8_t)(n & 0xFFu);
        int rc;
        if (_msc.dma) {
            memcpy(_msc_dma, p, blen);
            sys_cache_op(_msc_dma, blen, SYS_CACHE_OP_CLEAN);
            rc = usb_msc_command(cdb, 10, false, _msc_dma, _msc_dma_phy, blen);
        }
        else {
            rc = usb_msc_command(cdb, 10, false, (void*)p, 0, blen);
        }
        if (rc != 0)
            return -1;
        sector += n;
        count -= n;
        p += blen;
    }
    return 0;
}

int bsp_usb_msc_cntl(vdevice_t* vdev, int from_pid, int cmd,
        proto_t* in, proto_t* out) {
    (void)vdev;
    (void)from_pid;

    switch (cmd) {
    case USBMSC_CMD_STATS: {
        usbmsc_stats_t stats = _msc_stats;
        xhci_get_wait_stats(&stats);
        PF->add(out, &stats, sizeof(stats));
        return 0;
    }
    case USBMSC_CMD_AUTOMOUNT:
        bsp_usb_set_msc_auto_mount(proto_read_int(in) != 0);
        return 0;
    case USBMSC_CMD_INFO: {
        uint32_t ss = msc_sector_size();
        PF->addi(out, _msc.ready ? 1 : 0);
        PF->addi(out, _msc.sector_count);
        PF->addi(out, _msc.sector_size);
        PF->addi(out, (int)(MSC_MAX_READ_BYTES / ss));
        PF->addi(out, (int)(MSC_MAX_WRITE_BYTES / ss));
        return 0;
    }
    case USBMSC_CMD_READ: {
        uint32_t sector = (uint32_t)proto_read_int(in);
        uint32_t count = (uint32_t)proto_read_int(in);
        uint32_t max_count = MSC_MAX_READ_BYTES / msc_sector_size();
        if (!_msc.ready || count == 0 || count > max_count ||
                sector + count > _msc.sector_count)
            return -1;
        return usb_msc_read_sectors(sector, count, out);
    }
    case USBMSC_CMD_WRITE: {
        uint32_t sector = (uint32_t)proto_read_int(in);
        uint32_t count = (uint32_t)proto_read_int(in);
        int32_t sz = 0;
        void* data = proto_read(in, &sz);
        uint32_t max_count = MSC_MAX_WRITE_BYTES / msc_sector_size();
        if (!_msc.ready || count == 0 || count > max_count ||
                sector + count > _msc.sector_count || data == NULL)
            return -1;
        return usb_msc_write_sectors(sector, count, data, sz);
    }
    case USBMSC_CMD_FLUSH:
        return 0;
    default:
        return -1;
    }
}

/* ---- bluetooth: RTL8822CE transport is a follow-up (task #3) ---- */

int bsp_usb_bt_probe(bsp_usb_dev_t* dev, uint16_t vid, uint16_t pid,
        const uint8_t* cfg, int cfg_len) {
    (void)dev; (void)vid; (void)pid; (void)cfg; (void)cfg_len;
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
    (void)vdev; (void)from_pid; (void)cmd; (void)in; (void)out;
    return -1;
}