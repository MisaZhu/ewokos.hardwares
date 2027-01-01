/*
 * bsp_usb.c: raspix USB host abstraction on top of the polled DWC2 driver.
 *
 * One root port, one addressed device per slot, no split transactions:
 * FS/LS devices behind a high-speed hub cannot be served, and a board
 * whose 480Mbps data path is dead gets latched into FS/LS-only mode
 * (the state machine that used to live in usbhostd now sits here).
 *
 * Also owns the mass-storage policy for raspix: the bulk-only transport
 * and the fat32fsd auto-mount ride on dwc2's dedicated bulk channels and
 * are served through the bsp_usb_msc_* hooks of the shared usbhostd.
 */
#include <usb/bsp_usb.h>
#include <arch/bcm283x/dwc2.h>
#include <ewoksys/usbnet.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/mmio.h>
#include <ewoksys/vfs.h>
#include <ewoksys/proc.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/usbmsc.h>

#define BSP_USB_MAX_DEVS 8

/* interrupt-IN pacing: the shared layer passes bInterval through; a
   polled controller honours it as a floor and stretches it while the
   endpoint keeps NAKing */
#define BSP_USB_INT_MIN_INTERVAL_MS 8u
#define BSP_USB_INT_MAX_INTERVAL_MS 40u
#define BSP_USB_INT_IDLE_STRETCH_2 64u
#define BSP_USB_INT_IDLE_STRETCH_4 256u

/* the dwc2 port can latch a dead not_enabled state that only a full
   core re-init clears; reinit after this many consecutive reset fails */
#define BSP_USB_RESET_FAIL_REINIT 6u

struct bsp_usb_dev {
    bool used;
    uint8_t addr;
    bool low_speed;
    uint8_t ctrl_mps;
    /* single polled interrupt-IN endpoint (the HID report endpoint) */
    uint8_t int_ep_addr;
    uint16_t int_mps;
    uint8_t int_toggle;
    uint32_t int_interval_ms;
    uint64_t int_next_ms;
    uint32_t int_idle_polls;
};

static bsp_usb_dev_t _devs[BSP_USB_MAX_DEVS];
static uint8_t _next_address = 2;
static bool _prev_connected = false;
static uint32_t _reset_fail_streak = 0;
/* the root port negotiated high speed and the link is still up in that
   mode. Set by bsp_usb_root_port_reset(), cleared only when the port drops
   or the core is re-initialised -- deliberately NOT cleared once data
   starts moving, because "the link is high speed" has to stay true for as
   long as a hub hangs off it: combined with a non-HIGH device speed in
   bsp_usb_device_attach() it is what proves the device sits behind a
   high-speed hub, the one topology this controller cannot serve. */
static bool _pending_hs = false;
/* FS/LS-only mode is latched. Two reasons arm it: an FS/LS child of a
   high-speed hub (structural -- this controller has no split transactions,
   so it can never start working) and a 480Mbps data path that provably
   cannot move a byte (uConsole CM4). Both end up sticky, because a sticky
   latch is what stops the enumeration loop from re-probing a link speed
   that has already been ruled out; they differ only in how much evidence
   is needed first -- the structural one is certain on the first sighting,
   the TXERR one only after BSP_USB_HS_TXERR_LATCH consecutive failures. */
static bool _fs_only = false;
static bool _fs_only_sticky = false;
/* consecutive pure-TXERR SETUP failures on a freshly negotiated high-speed
   link. One sample is not proof: a device still waking after reset can miss
   a SETUP, and condemning the link on that single sample is what pinned a
   DevTerm to full speed forever after one bad chirp. Bounded all the same,
   because a board whose HS path really is dead must not re-probe it after
   every controller re-init either. dwc2_control_xfer() already retries each
   stage 3 times, so this is 3*3 SETUPS before the downgrade. */
#define BSP_USB_HS_TXERR_LATCH 3u
static uint32_t _hs_txerr_streak = 0;

/* CDC-ECM network state (see the net section at the bottom): declared here
   because the re-init / fs-only teardown paths above must drop it too */
#define NET_FRAME_MAX 1514u
#define NET_RX_SLOTS 4

typedef struct {
    bool claimed;
    bsp_usb_dev_t* dev;
    uint8_t ep_in;   /* endpoint addresses (with USB_ENDPOINT_IN on ep_in) */
    uint8_t ep_out;
    uint16_t mps_in;
    uint16_t mps_out;
    uint8_t toggle_in;
    uint8_t toggle_out;
    uint8_t mac[6];
    uint16_t mtu;
    /* small RX ring: POLL/RX drain the bulk-IN endpoint into it so the
       IPC worker never waits on the wire longer than one short try */
    uint8_t rx_buf[NET_RX_SLOTS][NET_FRAME_MAX];
    uint16_t rx_len[NET_RX_SLOTS];
    int rx_head;   /* next slot to pop */
    int rx_count;
} usb_net_t;

static usb_net_t _net;

static const char* _xfer_stage_name(uint32_t stage) {
    switch (stage) {
    case DWC2_XFER_STAGE_SETUP:  return "setup";
    case DWC2_XFER_STAGE_DATA:   return "data";
    case DWC2_XFER_STAGE_STATUS: return "status";
    default:                     return "none";
    }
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

/* ---- init / poll ---- */

int bsp_usb_init(void) {
    ewokos_addr_t base = mmio_map();
    if (base == 0) {
        slog("bsp_usb: mmio_map failed, running without usb\n");
        return 0;
    }
    if (dwc2_init(base) != 0) {
        slog("bsp_usb: dwc2 init failed, running without usb\n");
    }
    return 0;
}

int bsp_usb_reinit(void) {
    if (!dwc2_ready()) {
        return -1;
    }
    /* a re-init drops every device: the controller forgets all addresses,
       so the policy layer must re-enumerate the tree from scratch */
    memset(_devs, 0, sizeof(_devs));
    memset(&_net, 0, sizeof(_net));
    _next_address = 2;
    _prev_connected = false;
    _reset_fail_streak = 0;
    _pending_hs = false;
    _hs_txerr_streak = 0;
    /* carry a proven latch across the re-init, and tell the controller about
       it. These two used to drift apart here -- this flag cleared while
       dwc2's own stayed set -- which left the effective link speed
       depending on whichever path happened to run last */
    _fs_only = _fs_only_sticky;
    dwc2_force_fs_only(_fs_only_sticky);
    if (dwc2_reinit() != 0) {
        slog("bsp_usb: core reinit failed\n");
        return -1;
    }
    return 0;
}

void bsp_usb_poll(void) {
    /* everything is polled on demand; nothing to drain */
}

/* ---- root port (single) ---- */

int bsp_usb_root_port_count(void) {
    return 1;
}

bool bsp_usb_root_port_connected(int port) {
    if (port != 1) {
        return false;
    }
    return dwc2_port_connected();
}

uint32_t bsp_usb_root_port_changes(void) {
    bool conn;
    uint32_t changed;

    if (!dwc2_ready()) {
        return 0;
    }
    conn = dwc2_port_connected();
    changed = (conn != _prev_connected) ? 1u : 0u;
    _prev_connected = conn;
    if (!conn) {
        /* a fresh attach gets one high-speed probe again, but only when the
           latch was armed by a flaky data path. A structural latch survives:
           it describes what is wired to the port, which unplugging cannot
           change, and dwc2_reinit() itself reads as briefly disconnected --
           disarming there would undo the very re-init that armed it and the
           enumeration would never converge */
        if (!_fs_only_sticky) {
            _fs_only = false;
            dwc2_force_fs_only(false);
        }
        _pending_hs = false;
        _reset_fail_streak = 0;
        _hs_txerr_streak = 0;
        _next_address = 2;
    }
    dwc2_ack_port_change();
    return changed;
}

int bsp_usb_root_port_reset(int port) {
    int speed;

    if (port != 1 || !dwc2_ready()) {
        return -1;
    }
    _next_address = 2;
    speed = dwc2_reset_port();
    if (speed < 0) {
        _reset_fail_streak++;
        if (_reset_fail_streak >= BSP_USB_RESET_FAIL_REINIT) {
            slog("bsp_usb: core reinit after %u failed resets\n",
                    _reset_fail_streak);
            _reset_fail_streak = 0;
            (void)dwc2_reinit();
        }
        return -1;
    }
    _reset_fail_streak = 0;
    _pending_hs = (speed == BSP_USB_SPEED_HIGH);
    return speed;
}

/* ---- device lifecycle ---- */

bsp_usb_dev_t* bsp_usb_device_attach(int root_port, int speed,
        bsp_usb_dev_t* parent_hub, int hub_port) {
    bsp_usb_dev_t* dev = NULL;
    usb_setup_pkt_t setup;
    uint8_t addr;
    uint8_t ep0_mps;

    (void)parent_hub;
    (void)hub_port; /* the topology is inferred from _pending_hs + speed */
    if (root_port != 1 || !dwc2_ready()) {
        return NULL;
    }

    /*
     * No split transactions (see arch_bcm283x/dwc2.h): an FS/LS child of a
     * high-speed hub can never be served, so the SETUP below is guaranteed
     * to fail. It is also provably a child of a high-speed hub -- a directly
     * attached FS/LS device makes dwc2_reset_port() report FULL/LOW, so
     * _pending_hs can only still be set if a hub took the link to 480Mbps.
     * Don't burn the attempt: drop the link to full speed now, so the hub
     * re-enumerates at FS and its children become reachable. This is the
     * case the pure-TXERR latch below cannot catch, because a FS/LS child of
     * a HS hub typically dies as a timeout or a NAK rather than a TXERR.
     *
     * raspi5 pins its dwc2 unconditionally (BSP_USB_DWC2_FORCE_FS_ONLY) as
     * it only ever drives the uConsole CM5's onboard hub; raspix also covers
     * boards with a high-speed device straight on the root port, so 480Mbps
     * is kept until a topology actually needs the downgrade.
     */
    if (_pending_hs && !_fs_only && speed != BSP_USB_SPEED_HIGH) {
        slog("bsp_usb: fs/ls device behind a high-speed hub and no split "
                "support, forcing fs-only mode\n");
        _fs_only = true;
        _fs_only_sticky = true;
        dwc2_force_fs_only(true);
        /* the re-init forgets every address, so no local handle may outlive
           it -- the same teardown bsp_usb_reinit() does, minus the latch.
           The policy layer sees this as an unreachable hub, drops its tree
           and re-walks from the root, which now comes up at full speed. */
        memset(_devs, 0, sizeof(_devs));
        memset(&_net, 0, sizeof(_net));
        _next_address = 2;
        _reset_fail_streak = 0;
        _pending_hs = false;
        (void)dwc2_reinit();
        return NULL;
    }

    for (int i = 0; i < BSP_USB_MAX_DEVS; ++i) {
        if (!_devs[i].used) {
            dev = &_devs[i];
            break;
        }
    }
    if (dev == NULL) {
        return NULL;
    }

    addr = _next_address++;
    if (addr == 0 || addr > 126) {
        _next_address = 2;
        addr = _next_address++;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_OUT;
    setup.bRequest = USB_REQ_SET_ADDRESS;
    setup.wValue = addr;
    /* USB 2.0 fixes EP0 at 64 bytes for a high-speed device, and Linux starts
       from maxpacket = 64 for this very SET_ADDRESS rather than the
       full-speed 8. The smaller value is harmless on the OUT side, where it
       only bounds what the host sends, but it is what the core measures an
       incoming packet against. */
    ep0_mps = (speed == BSP_USB_SPEED_HIGH) ? 64 : 8;
    if (dwc2_control_xfer(0, speed == BSP_USB_SPEED_LOW, ep0_mps,
            &setup, NULL, false) < 0) {
        bool txerr = dwc2_last_xfer_txerr();
        uint32_t hprt = dwc2_port_status();
        uint32_t hcint = dwc2_last_xfer_hcint();
        uint32_t stage = dwc2_last_xfer_stage();

        /*
         * slog, not klog: a handheld has no console, and this is the only
         * place that knows why the very first SETUP died. Decoding HPRT
         * separates three failures that are indistinguishable from up
         * here -- a device that simply never answers (connected, enabled,
         * no TXERR), a 480Mbps data path that cannot move a byte (TXERR),
         * and a port the host had to give up on or that is browning out
         * (ENA clear, or over-current active because VBUS cannot feed what
         * is plugged into it).
         */
        slog("bsp_usb: set_address %u failed speed=%d txerr=%d hprt=%08x "
                "conn=%d ena=%d ovrcurr=%d pwr=%d linest=%u spd=%u\n",
                (unsigned)addr, speed, (int)txerr, hprt,
                (int)((hprt & DWC2_HPRT_CONNSTAT) != 0),
                (int)((hprt & DWC2_HPRT_ENA) != 0),
                (int)((hprt & DWC2_HPRT_OVRCURRACT) != 0),
                (int)((hprt & DWC2_HPRT_PWR) != 0),
                (unsigned)((hprt >> DWC2_HPRT_LINESTS_SHIFT) & 3u),
                (unsigned)((hprt >> DWC2_HPRT_SPEED_SHIFT) & 3u));

        /*
         * And the handshake itself. "txerr" is one bit out of eleven, and the
         * other ten are what actually locate the fault: ack/nak/stall prove a
         * device is on the bus and answering, which turns this from a wiring
         * problem back into a software one; ahberr points at the DMA buffer
         * rather than at the wire. The stage matters just as much, because
         * SET_ADDRESS is a SETUP followed by a zero-length IN status -- a
         * device that takes the SETUP and then vanishes on the status stage is
         * alive and merely unhappy, and that reads exactly like a dead link if
         * the two are not told apart.
         */
        slog("bsp_usb: set_address %u failed stage=%s hcint=%08x "
                "ack=%d nak=%d stall=%d nyet=%d txerr=%d bbl=%d dt=%d ahb=%d xfrc=%d\n",
                (unsigned)addr, _xfer_stage_name(stage), hcint,
                (int)((hcint & DWC2_HCINT_ACK) != 0),
                (int)((hcint & DWC2_HCINT_NAK) != 0),
                (int)((hcint & DWC2_HCINT_STALL) != 0),
                (int)((hcint & DWC2_HCINT_NYET) != 0),
                (int)((hcint & DWC2_HCINT_TXERR) != 0),
                (int)((hcint & DWC2_HCINT_BBLERR) != 0),
                (int)((hcint & DWC2_HCINT_DTERR) != 0),
                (int)((hcint & DWC2_HCINT_AHBERR) != 0),
                (int)((hcint & DWC2_HCINT_XFRC) != 0));

        /* The port negotiated high speed but the device never answers a
           single SETUP (instant TXERR): the 480Mbps data path is dead on
           this board. Latch FS/LS-only so the next reset suppresses the
           chirp and the device enumerates at full speed, instead of
           reset-hammering until the chirp randomly fails. Re-init the
           core too: flipping FSLSSUPP while the port is still enabled in
           HS mode wedges the port-enable state machine.

           Only the SETUP stage counts, though. A failure in the status or
           data stage means the device ACKed the SETUP, which is positive
           proof that 480Mbps just moved bytes -- downgrading on that
           evidence throws away the one link speed known to reach the
           device. */
        if (_pending_hs && !_fs_only && txerr &&
                stage == DWC2_XFER_STAGE_SETUP) {
            if (++_hs_txerr_streak >= BSP_USB_HS_TXERR_LATCH) {
                slog("bsp_usb: hs data path dead (pure txerr x%u), "
                        "force fs-only mode\n", _hs_txerr_streak);
                _hs_txerr_streak = 0;
                _fs_only = true;
                _fs_only_sticky = true;
                dwc2_force_fs_only(true);
                (void)dwc2_reinit();
            }
            else {
                slog("bsp_usb: txerr on a high-speed link (%u/%u), "
                        "re-probing before downgrading\n",
                        _hs_txerr_streak, BSP_USB_HS_TXERR_LATCH);
            }
        }
        else if (!txerr || stage != DWC2_XFER_STAGE_SETUP) {
            _hs_txerr_streak = 0;
        }
        return NULL;
    }
    _hs_txerr_streak = 0;
    usleep(10000); /* USB spec: new address is valid after 2ms */

    memset(dev, 0, sizeof(*dev));
    dev->used = true;
    dev->addr = addr;
    dev->low_speed = (speed == BSP_USB_SPEED_LOW);
    dev->ctrl_mps = ep0_mps;
    return dev;
}

void bsp_usb_device_detach(bsp_usb_dev_t* dev) {
    if (dev == NULL || !dev->used) {
        return;
    }
    memset(dev, 0, sizeof(*dev));
}

int bsp_usb_device_update_mps0(bsp_usb_dev_t* dev, uint8_t mps0) {
    if (dev == NULL || !dev->used) {
        return -1;
    }
    dev->ctrl_mps = mps0;
    return 0;
}

/* no TT bookkeeping needed: devices behind an FS hub are reached by
   their own address, FS/LS behind a HS hub is simply impossible here */
int bsp_usb_device_configure_hub(bsp_usb_dev_t* dev, int num_ports) {
    (void)dev;
    (void)num_ports;
    return 0;
}

/* ---- transfers ---- */

int bsp_usb_control_xfer(bsp_usb_dev_t* dev, const usb_setup_pkt_t* setup,
        void* data, bool dir_in) {
    if (dev == NULL || !dev->used) {
        return -1;
    }
    return dwc2_control_xfer(dev->addr, dev->low_speed, dev->ctrl_mps,
            setup, data, dir_in);
}

int bsp_usb_int_in_open(bsp_usb_dev_t* dev, uint8_t ep_addr, uint16_t mps,
        uint8_t interval) {
    uint32_t iv;

    if (dev == NULL || !dev->used) {
        return -1;
    }
    iv = interval == 0 ? 10u : interval;
    if (iv < BSP_USB_INT_MIN_INTERVAL_MS) {
        iv = BSP_USB_INT_MIN_INTERVAL_MS;
    }
    if (iv > BSP_USB_INT_MAX_INTERVAL_MS) {
        iv = BSP_USB_INT_MAX_INTERVAL_MS;
    }
    dev->int_ep_addr = ep_addr;
    dev->int_mps = mps;
    dev->int_toggle = 0;
    dev->int_interval_ms = iv;
    dev->int_next_ms = 0;
    dev->int_idle_polls = 0;
    return 0;
}

/* effective cadence: base interval while data flows, stretched once the
   endpoint keeps NAKing, snapped back by the first report with data */
static uint32_t int_in_interval(const bsp_usb_dev_t* dev) {
    uint32_t iv = dev->int_interval_ms;
    if (dev->int_idle_polls >= BSP_USB_INT_IDLE_STRETCH_4) {
        iv *= 4u;
    }
    else if (dev->int_idle_polls >= BSP_USB_INT_IDLE_STRETCH_2) {
        iv *= 2u;
    }
    if (iv > BSP_USB_INT_MAX_INTERVAL_MS) {
        iv = BSP_USB_INT_MAX_INTERVAL_MS;
    }
    return iv;
}

int bsp_usb_int_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    uint64_t now;
    int ret;

    if (dev == NULL || !dev->used || dev->int_ep_addr != ep_addr ||
            dev->int_mps == 0) {
        return 0;
    }
    now = kernel_tic_ms(0);
    if (now < dev->int_next_ms) {
        return 0;
    }
    dev->int_next_ms = now + int_in_interval(dev);

    ret = dwc2_int_in_xfer(dev->addr, dev->low_speed, ep_addr & 0x0Fu,
            dev->int_mps, &dev->int_toggle, buf, (uint16_t)size);
    if (ret == DWC2_XFER_RETRY) {
        return -2; /* endpoint STALL: let the policy layer clear halt */
    }
    if (ret > 0) {
        /* real data arrived: restore the base cadence immediately */
        dev->int_idle_polls = 0;
        dev->int_next_ms = now + dev->int_interval_ms;
        return ret;
    }
    if (ret == 0) {
        dev->int_idle_polls++;
        return 0;
    }
    dev->int_idle_polls++;
    return -1;
}

/* generic bulk API stays stubbed: the MSC path below uses dwc2's
   dedicated bulk channels with its own retry/recovery policy */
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

/* polled bulk IN (BT ACL/events): no consumer on this machine */
int bsp_usb_bulk_in_poll(bsp_usb_dev_t* dev, uint8_t ep_addr, void* buf,
        int size) {
    (void)dev;
    (void)ep_addr;
    (void)buf;
    (void)size;
    return -1;
}

int bsp_usb_ep_clear_halt(bsp_usb_dev_t* dev, uint8_t ep_addr) {
    usb_setup_pkt_t setup;
    int ret;

    if (dev == NULL || !dev->used) {
        return -1;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_EP_OUT;
    setup.bRequest = USB_REQ_CLEAR_FEATURE;
    setup.wValue = USB_FEAT_ENDPOINT_HALT;
    setup.wIndex = ep_addr;
    ret = bsp_usb_control_xfer(dev, &setup, NULL, false);
    if (dev->int_ep_addr == ep_addr) {
        dev->int_toggle = 0;
    }
    return ret;
}

/* ---------------- mass storage (bulk-only transport) ---------------- */

#define MSC_BULK_TIMEOUT_MS 2000u
#define MSC_CBW_TIMEOUT_MS 500u
#define MSC_NAK_RETRIES 3000

typedef struct {
    bool ready;
    bool claimed;
    bsp_usb_dev_t* dev;
    uint8_t iface_num;
    uint8_t ep_in;   /* endpoint address (with USB_ENDPOINT_IN) */
    uint8_t ep_out;
    uint16_t mps_in;
    uint16_t mps_out;
    uint8_t toggle_in;
    uint8_t toggle_out;
    uint32_t tag;
    uint32_t sector_count;
    uint32_t sector_size;
    int child_pid;
} usb_msc_t;

static usb_msc_t _msc;

/* one bulk transaction with the NAK retry loop: flash devices NAK while
   programming, so retry until the phase moves or a hard error aborts */
static int msc_bulk_xfer(bool dir_in, uint8_t ep_addr, uint16_t mps,
        uint8_t* toggle, void* data, uint32_t len, uint32_t timeout_ms) {
    int tries = 0;
    int xret;

    do {
        xret = dwc2_bulk_xfer(dir_in, _msc.dev->addr, _msc.dev->low_speed,
                ep_addr & 0x0Fu, mps, toggle, data, len, timeout_ms);
        if (xret == DWC2_XFER_RETRY && (++tries % 50) == 0) {
            usleep(1000);
        }
    } while (xret == DWC2_XFER_RETRY && tries < MSC_NAK_RETRIES);
    return xret;
}

static void msc_recover(void) {
    dwc2_msc_recover(_msc.dev->addr, _msc.dev->low_speed,
            _msc.dev->ctrl_mps, _msc.iface_num, _msc.ep_in, _msc.ep_out);
    _msc.toggle_in = 0;
    _msc.toggle_out = 0;
}

/* CBW -> optional data phase -> CSW. dir_in: data phase is IN.
   Returns 0 on CSW status "passed", -1 otherwise. */
static int usb_msc_command(const uint8_t* cdb, uint8_t cdb_len, bool dir_in,
        void* data, uint32_t data_len) {
    usb_cbw_t cbw;
    usb_csw_t csw;
    uint8_t* payload = NULL;
    uint32_t tag;
    int ret = -1;

    if (!_msc.claimed || _msc.dev == NULL || cdb_len > 16) {
        return -1;
    }
    if (data_len > 0) {
        payload = (uint8_t*)malloc(data_len);
        if (payload == NULL) {
            return -1;
        }
        if (!dir_in) {
            memcpy(payload, data, data_len);
        }
    }

    for (int attempt = 0; attempt < 2; ++attempt) {
        tag = ++_msc.tag;
        if (tag == 0) {
            tag = ++_msc.tag;
        }
        memset(&cbw, 0, sizeof(cbw));
        cbw.dCBWSignature = USB_MSC_CBW_SIG;
        cbw.dCBWTag = tag;
        cbw.dCBWDataTransferLength = data_len;
        cbw.bmCBWFlags = dir_in ? 0x80u : 0x00u;
        cbw.bCBWLUN = 0;
        cbw.bCBWCBLength = cdb_len;
        memcpy(cbw.CBWCB, cdb, cdb_len);

        if (msc_bulk_xfer(false, _msc.ep_out, _msc.mps_out, &_msc.toggle_out,
                &cbw, sizeof(cbw), MSC_CBW_TIMEOUT_MS) != (int)sizeof(cbw)) {
            msc_recover();
            continue;
        }

        if (data_len > 0) {
            int xret = msc_bulk_xfer(dir_in,
                    dir_in ? _msc.ep_in : _msc.ep_out,
                    dir_in ? _msc.mps_in : _msc.mps_out,
                    dir_in ? &_msc.toggle_in : &_msc.toggle_out,
                    payload, data_len, MSC_BULK_TIMEOUT_MS);
            if (xret != (int)data_len) {
                msc_recover();
                continue;
            }
        }

        if (msc_bulk_xfer(true, _msc.ep_in, _msc.mps_in, &_msc.toggle_in,
                &csw, sizeof(csw), MSC_BULK_TIMEOUT_MS) != (int)sizeof(csw)) {
            msc_recover();
            continue;
        }

        if (csw.dCSWSignature != USB_MSC_CSW_SIG || csw.dCSWTag != tag) {
            msc_recover();
            continue;
        }
        if (csw.bCSWStatus != 0) {
            ret = -1;
            goto out;
        }
        if (dir_in && data != NULL && data_len > 0) {
            memcpy(data, payload, data_len);
        }
        ret = 0;
        goto out;
    }

out:
    free(payload);
    return ret;
}

static int usb_msc_test_unit_ready(void) {
    uint8_t cdb[6];
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_TEST_UNIT_READY;
    return usb_msc_command(cdb, 6, false, NULL, 0);
}

static int usb_msc_sync_cache(void) {
    uint8_t cdb[10];
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_SYNC_CACHE10;
    return usb_msc_command(cdb, 10, false, NULL, 0);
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

    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_INQUIRY;
    cdb[4] = sizeof(inquiry);
    memset(inquiry, 0, sizeof(inquiry));
    if (usb_msc_command(cdb, 6, true, inquiry, sizeof(inquiry)) != 0) {
        slog("bsp_usb: msc inquiry_failed addr=%u\n", dev->addr);
        memset(&_msc, 0, sizeof(_msc));
        return -1;
    }
    slog("bsp_usb: msc inquiry addr=%u type=%02x vendor=%.8s product=%.16s\n",
            dev->addr, inquiry[0], (const char*)(inquiry + 8),
            (const char*)(inquiry + 16));

    /* media may need a spin-up/debounce window after plug-in */
    {
        int ready = -1;
        for (int i = 0; i < 20; ++i) {
            ready = usb_msc_test_unit_ready();
            if (ready == 0) {
                break;
            }
            usleep(100000);
        }
        if (ready != 0) {
            slog("bsp_usb: msc not_ready addr=%u\n", dev->addr);
            memset(&_msc, 0, sizeof(_msc));
            return -1;
        }
    }

    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_READ_CAPACITY10;
    memset(capacity, 0, sizeof(capacity));
    if (usb_msc_command(cdb, 10, true, capacity, sizeof(capacity)) != 0) {
        slog("bsp_usb: msc read_capacity_failed addr=%u\n", dev->addr);
        memset(&_msc, 0, sizeof(_msc));
        return -1;
    }
    /* READ CAPACITY returns the last LBA; sector_count is last_lba + 1 */
    _msc.sector_count = be32(capacity) + 1u;
    _msc.sector_size = be32(capacity + 4);
    if (_msc.sector_size != USB_MSC_SECTOR_SIZE) {
        slog("bsp_usb: msc unsupported_sector_size=%u addr=%u\n",
                _msc.sector_size, dev->addr);
        memset(&_msc, 0, sizeof(_msc));
        return -1;
    }
    _msc.ready = true;
    slog("bsp_usb: msc attached addr=%u sectors=%u size=%u\n",
            dev->addr, _msc.sector_count, _msc.sector_size);

    /* auto-mount the FAT32 volume: spawn a fat32fsd bound to this device.
       A stale mount left by a daemon that did not exit blocks the new
       mount, so skip the spawn in that case instead of double-mounting. */
    {
        fsinfo_t mnt_info;
        if (vfs_get_by_name("/mnt/udisk0", &mnt_info) == 0) {
            slog("bsp_usb: msc mount busy, /mnt/udisk0 still mounted\n");
        }
        else {
            int pid = fork();
            if (pid == 0) {
                proc_detach();
                if (proc_exec("/drivers/fat32fsd -u /dev/hid0 /mnt/udisk0") != 0) {
                    exit(-1);
                }
            }
            else if (pid > 0) {
                _msc.child_pid = pid;
                slog("bsp_usb: msc mounting /mnt/udisk0 pid=%d\n", pid);
            }
            else {
                slog("bsp_usb: msc mount_fork_failed\n");
            }
        }
    }
    return 0;
}

/* scan the config descriptor for a bulk-only mass-storage interface and
   claim it; only the first MSC interface is used */
int bsp_usb_msc_probe(bsp_usb_dev_t* dev, const uint8_t* cfg, int cfg_len) {
    const usb_iface_desc_t* msc_iface = NULL;
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t mps_in = 0, mps_out = 0;

    if (dev == NULL || cfg == NULL || _msc.claimed || _msc.ready) {
        return -1;
    }

    for (int off = 0; off + 2 <= cfg_len; ) {
        uint8_t len = cfg[off];
        uint8_t type = cfg[off + 1];

        if (len < 2 || off + len > cfg_len) {
            break;
        }
        if (type == USB_DESC_INTERFACE && len >= sizeof(usb_iface_desc_t)) {
            const usb_iface_desc_t* iface = (const usb_iface_desc_t*)(cfg + off);
            if (iface->bInterfaceClass == USB_CLASS_MSC &&
                    iface->bInterfaceProtocol == USB_MSC_PROTO_BBB &&
                    (iface->bInterfaceSubClass == USB_MSC_SUBCLASS_SCSI ||
                     iface->bInterfaceSubClass == USB_MSC_SUBCLASS_UFI)) {
                if (msc_iface == NULL) {
                    msc_iface = iface;
                    ep_in = 0;
                    ep_out = 0;
                }
            }
            else {
                /* endpoints belong to the preceding interface only */
                msc_iface = NULL;
            }
        }
        else if (type == USB_DESC_ENDPOINT && msc_iface != NULL &&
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

    if (msc_iface == NULL || ep_in == 0 || ep_out == 0) {
        return -1;
    }
    slog("bsp_usb: msc found addr=%u iface=%u subclass=%u ep_in=%02x ep_out=%02x\n",
            dev->addr, msc_iface->bInterfaceNumber, msc_iface->bInterfaceSubClass,
            ep_in, ep_out);
    return msc_attach(dev, msc_iface->bInterfaceNumber,
            ep_in, ep_out, mps_in, mps_out);
}

/* device (or the tree it sits on) is gone: tell the fs daemon to exit
   and drop all MSC state. Safe to call when nothing is attached. */
void bsp_usb_msc_detach(bsp_usb_dev_t* dev) {
    if (!_msc.claimed || _msc.dev != dev) {
        return;
    }
    slog("bsp_usb: msc detached addr=%u\n", _msc.dev->addr);
    if (_msc.child_pid > 0) {
        /* fire-and-forget: the device is already gone, the daemon only
           needs the hint to unmount and exit */
        dev_cntl_by_pid(_msc.child_pid, USBFS_CMD_QUIT, NULL, NULL);
    }
    memset(&_msc, 0, sizeof(_msc));
}

bool bsp_usb_msc_attached(bsp_usb_dev_t* dev) {
    return _msc.claimed && _msc.dev == dev;
}

/* sector transport served to fat32fsd over FS_CMD_DEV_CNTL */
static int usb_msc_read_sectors(uint32_t sector, uint32_t count, proto_t* out) {
    uint8_t cdb[10];
    uint32_t len = count * USB_MSC_SECTOR_SIZE;
    uint8_t buf[USBMSC_MAX_SECTORS * USB_MSC_SECTOR_SIZE];

    if (len > sizeof(buf)) {
        return -1;
    }
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_READ10;
    put_be32(cdb + 2, sector);
    cdb[7] = (uint8_t)(count >> 8);
    cdb[8] = (uint8_t)(count & 0xFFu);
    if (usb_msc_command(cdb, 10, true, buf, len) != 0) {
        return -1;
    }
    PF->add(out, buf, len);
    return 0;
}

static int usb_msc_write_sectors(uint32_t sector, uint32_t count,
        const void* data, int32_t data_len) {
    uint8_t cdb[10];
    uint32_t len = count * USB_MSC_SECTOR_SIZE;

    if ((uint32_t)data_len < len) {
        return -1;
    }
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = SCSI_OPCODE_WRITE10;
    put_be32(cdb + 2, sector);
    cdb[7] = (uint8_t)(count >> 8);
    cdb[8] = (uint8_t)(count & 0xFFu);
    return usb_msc_command(cdb, 10, false, (void*)data, len);
}

int bsp_usb_msc_cntl(vdevice_t* vdev, int from_pid, int cmd,
        proto_t* in, proto_t* out) {
    (void)vdev;
    (void)from_pid;

    switch (cmd) {
    case USBMSC_CMD_INFO:
        PF->addi(out, _msc.ready ? 1 : 0);
        PF->addi(out, _msc.sector_count);
        PF->addi(out, _msc.sector_size);
        return 0;
    case USBMSC_CMD_READ: {
        uint32_t sector = (uint32_t)proto_read_int(in);
        uint32_t count = (uint32_t)proto_read_int(in);
        if (!_msc.ready || count == 0 || count > USBMSC_MAX_SECTORS ||
                sector + count > _msc.sector_count) {
            return -1;
        }
        return usb_msc_read_sectors(sector, count, out);
    }
    case USBMSC_CMD_WRITE: {
        uint32_t sector = (uint32_t)proto_read_int(in);
        uint32_t count = (uint32_t)proto_read_int(in);
        int32_t sz = 0;
        void* data = proto_read(in, &sz);
        if (!_msc.ready || count == 0 || count > USBMSC_MAX_SECTORS ||
                sector + count > _msc.sector_count || data == NULL) {
            return -1;
        }
        return usb_msc_write_sectors(sector, count, data, sz);
    }
    case USBMSC_CMD_FLUSH:
        if (!_msc.ready) {
            return 0;
        }
        return (usb_msc_sync_cache() == 0) ? 0 : -1;
    default:
        return -1;
    }
}

/* bluetooth HCI over USB (Intel combo cards): x86-only service */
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

/* ---------------- CDC Ethernet (ECM) network ----------------
 * Claims the first CDC-ECM function (QEMU usb-net on the raspi machines;
 * real boards could hang the same class of adapter off the root port).
 * The notification interrupt endpoint is deliberately not served: the
 * link is treated as always-up while claimed, frames move over the bulk
 * pair, and a board net driver (usbnetd) re-publishes them on /dev/eth0
 * through USBNET_CMD_* dev_cntl. */

/* a full frame is up to 24 bulk packets and the dwc2 core schedules them
   across USB frames (~1ms each), so a short try times out mid-frame and
   leaves the endpoint desynced. Empty endpoints NAK on the first poll,
   so a generous ceiling costs nothing when there is no data. */
#define NET_RX_TRY_TIMEOUT_MS 100u
#define NET_TX_TIMEOUT_MS 100u

#define CDC_CLASS_COMM 0x02u
#define CDC_SUBCLASS_ECM 0x06u
#define CDC_CLASS_DATA 0x0Au
#define CDC_FUNC_UNION 0x06u
#define CDC_FUNC_ETHERNET 0x0Fu
#define CDC_REQ_SET_ETHERNET_PACKET_FILTER 0x43u
#define USB_DESC_STRING 0x03u

static void net_rx_push(const uint8_t* frame, uint32_t len) {
    int slot = (_net.rx_head + _net.rx_count) % NET_RX_SLOTS;
    memcpy(_net.rx_buf[slot], frame, len);
    _net.rx_len[slot] = (uint16_t)len;
    _net.rx_count++;
}

/* try to land up to `tries` frames; a NAK (no data) ends the drain */
static void net_rx_drain(int tries) {
    uint8_t frame[NET_FRAME_MAX];
    while (_net.rx_count < NET_RX_SLOTS && tries-- > 0) {
        int ret = dwc2_bulk_xfer(true, _net.dev->addr, _net.dev->low_speed,
                _net.ep_in & 0x0Fu, _net.mps_in, &_net.toggle_in,
                frame, NET_FRAME_MAX, NET_RX_TRY_TIMEOUT_MS);
        if (ret <= 0) {
            break;
        }
        net_rx_push(frame, (uint32_t)ret);
    }
}

static int net_tx(const uint8_t* frame, uint32_t len) {
    int ret = dwc2_bulk_xfer(false, _net.dev->addr, _net.dev->low_speed,
            _net.ep_out & 0x0Fu, _net.mps_out, &_net.toggle_out,
            (void*)frame, len, NET_TX_TIMEOUT_MS);
    if (ret != (int)len) {
        return -1;
    }
    /* a frame that is an exact multiple of the packet size needs a ZLP
       to tell the device the transfer is over (QEMU usb-net flushes the
       frame on the short packet or the ZLP, never on the full one) */
    if (_net.mps_out != 0 && (len % _net.mps_out) == 0) {
        ret = dwc2_bulk_xfer(false, _net.dev->addr, _net.dev->low_speed,
                _net.ep_out & 0x0Fu, _net.mps_out, &_net.toggle_out,
                (void*)frame, 0, NET_TX_TIMEOUT_MS);
        if (ret < 0) {
            return -1;
        }
    }
    return 0;
}

static int net_hexval(uint8_t c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* the ECM iMACAddress string is 12 hex digits (UTF-16LE in the descriptor) */
static int net_read_mac(bsp_usb_dev_t* dev, uint8_t str_idx, uint8_t* mac) {
    uint8_t buf[64];
    usb_setup_pkt_t setup;
    int ret;

    if (str_idx == 0) {
        return -1;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_IN;
    setup.bRequest = USB_REQ_GET_DESCRIPTOR;
    setup.wValue = (uint16_t)((USB_DESC_STRING << 8) | str_idx);
    setup.wIndex = 0x0409; /* US English */
    setup.wLength = sizeof(buf);
    memset(buf, 0, sizeof(buf));
    ret = bsp_usb_control_xfer(dev, &setup, buf, true);
    if (ret < 4 || buf[1] != USB_DESC_STRING) {
        return -1;
    }
    for (int i = 0; i < 6; ++i) {
        int hi = net_hexval(buf[2 + i * 4]);
        int lo = net_hexval(buf[4 + i * 4]);
        if (hi < 0 || lo < 0) {
            return -1;
        }
        mac[i] = (uint8_t)((hi << 4) | lo);
    }
    return 0;
}

/* pass 1: the ECM control interface and its functional descriptors
   (union -> data interface, ethernet -> MAC string index + MTU) */
static int net_find_ecm(const uint8_t* cfg, int cfg_len, uint8_t* ctrl_iface,
        uint8_t* data_iface, uint8_t* mac_str_idx, uint16_t* mtu) {
    const usb_iface_desc_t* cur_iface = NULL;

    *ctrl_iface = 0xFFu;
    *data_iface = 0xFFu;
    *mac_str_idx = 0;
    *mtu = 1500;
    for (int off = 0; off + 2 <= cfg_len; ) {
        uint8_t len = cfg[off];
        uint8_t type = cfg[off + 1];
        if (len < 2 || off + len > cfg_len) {
            break;
        }
        if (type == USB_DESC_INTERFACE && len >= sizeof(usb_iface_desc_t)) {
            cur_iface = (const usb_iface_desc_t*)(cfg + off);
            if (cur_iface->bInterfaceClass == CDC_CLASS_COMM &&
                    cur_iface->bInterfaceSubClass == CDC_SUBCLASS_ECM) {
                *ctrl_iface = cur_iface->bInterfaceNumber;
            }
        }
        else if (type == USB_DESC_CS_INTERFACE && cur_iface != NULL &&
                *ctrl_iface != 0xFFu &&
                cur_iface->bInterfaceNumber == *ctrl_iface && len >= 3) {
            uint8_t sub = cfg[off + 2];
            if (sub == CDC_FUNC_UNION && len >= 5) {
                *data_iface = cfg[off + 4]; /* first slave interface */
            }
            else if (sub == CDC_FUNC_ETHERNET && len >= 13) {
                *mac_str_idx = cfg[off + 3];
                *mtu = (uint16_t)(cfg[off + 8] | (cfg[off + 9] << 8));
            }
        }
        off += len;
    }
    return (*ctrl_iface != 0xFFu && *data_iface != 0xFFu) ? 0 : -1;
}

int bsp_usb_net_probe(bsp_usb_dev_t* dev, const uint8_t* cfg, int cfg_len) {
    uint8_t ctrl_iface, data_iface, mac_str_idx;
    uint16_t mtu;
    uint8_t data_alt = 0, ep_in = 0, ep_out = 0;
    uint16_t mps_in = 0, mps_out = 0;
    const usb_iface_desc_t* cur_iface = NULL;
    usb_setup_pkt_t setup;
    uint8_t mac[6];
    uint8_t alt_cfg[256];

    if (dev == NULL || cfg == NULL || _net.claimed) {
        return -1;
    }

    if (net_find_ecm(cfg, cfg_len, &ctrl_iface, &data_iface,
            &mac_str_idx, &mtu) != 0) {
        /* QEMU usb-net lists RNDIS first (config value 2) and CDC-ECM
           second (config value 1); usbhostd selected the first descriptor.
           Fetch config index 1 and switch the device over if it is ECM. */
        uint8_t head[9];
        memset(&setup, 0, sizeof(setup));
        setup.bmRequestType = USB_REQTYPE_STD_IN;
        setup.bRequest = USB_REQ_GET_DESCRIPTOR;
        setup.wValue = (uint16_t)((USB_DESC_CONFIG << 8) | 1);
        setup.wLength = sizeof(head);
        if (bsp_usb_control_xfer(dev, &setup, head, true) < (int)sizeof(head) ||
                head[1] != USB_DESC_CONFIG) {
            return -1;
        }
        uint16_t total = (uint16_t)(head[2] | (head[3] << 8));
        if (total < 9 || total > sizeof(alt_cfg)) {
            return -1;
        }
        setup.wLength = total;
        if (bsp_usb_control_xfer(dev, &setup, alt_cfg, true) < (int)total ||
                net_find_ecm(alt_cfg, total, &ctrl_iface, &data_iface,
                    &mac_str_idx, &mtu) != 0) {
            return -1;
        }
        memset(&setup, 0, sizeof(setup));
        setup.bmRequestType = USB_REQTYPE_STD_OUT;
        setup.bRequest = USB_REQ_SET_CONFIGURATION;
        setup.wValue = alt_cfg[5];
        if (bsp_usb_control_xfer(dev, &setup, NULL, false) < 0) {
            slog("bsp_usb: net set_configuration(%u) failed addr=%u\n",
                    alt_cfg[5], dev->addr);
            return -1;
        }
        slog("bsp_usb: net switched to ECM config %u addr=%u\n",
                alt_cfg[5], dev->addr);
        cfg = alt_cfg;
        cfg_len = total;
    }

    /* pass 2: the data-interface alt setting that carries the bulk pair
       (alt 0 has no endpoints; endpoints belong to the interface
       descriptor immediately preceding them) */
    cur_iface = NULL;
    for (int off = 0; off + 2 <= cfg_len; ) {
        uint8_t len = cfg[off];
        uint8_t type = cfg[off + 1];
        if (len < 2 || off + len > cfg_len) {
            break;
        }
        if (type == USB_DESC_INTERFACE && len >= sizeof(usb_iface_desc_t)) {
            cur_iface = (const usb_iface_desc_t*)(cfg + off);
            ep_in = 0;
            ep_out = 0;
            if (cur_iface->bInterfaceClass == CDC_CLASS_DATA &&
                    cur_iface->bInterfaceNumber == data_iface &&
                    cur_iface->bAlternateSetting != 0) {
                data_alt = cur_iface->bAlternateSetting;
            }
        }
        else if (type == USB_DESC_ENDPOINT && cur_iface != NULL &&
                len >= sizeof(usb_ep_desc_t) &&
                cur_iface->bInterfaceClass == CDC_CLASS_DATA &&
                cur_iface->bInterfaceNumber == data_iface &&
                cur_iface->bAlternateSetting == data_alt && data_alt != 0) {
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
    if (data_alt == 0 || ep_in == 0 || ep_out == 0) {
        return -1;
    }

    /* select the data alt setting, then read the MAC and open the filter */
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_STD_IFACE_OUT;
    setup.bRequest = USB_REQ_SET_INTERFACE;
    setup.wValue = data_alt;
    setup.wIndex = data_iface;
    if (bsp_usb_control_xfer(dev, &setup, NULL, false) < 0) {
        slog("bsp_usb: net set_interface failed addr=%u\n", dev->addr);
        return -1;
    }
    if (net_read_mac(dev, mac_str_idx, mac) != 0) {
        slog("bsp_usb: net mac string read failed addr=%u\n", dev->addr);
        return -1;
    }
    memset(&setup, 0, sizeof(setup));
    setup.bmRequestType = USB_REQTYPE_CLASS_IFACE_OUT;
    setup.bRequest = CDC_REQ_SET_ETHERNET_PACKET_FILTER;
    /* promiscuous | all-multicast | directed | broadcast */
    setup.wValue = 0x0Fu;
    setup.wIndex = ctrl_iface;
    if (bsp_usb_control_xfer(dev, &setup, NULL, false) < 0) {
        slog("bsp_usb: net packet filter failed addr=%u\n", dev->addr);
        return -1;
    }

    memset(&_net, 0, sizeof(_net));
    _net.claimed = true;
    _net.dev = dev;
    _net.ep_in = ep_in;
    _net.ep_out = ep_out;
    _net.mps_in = mps_in == 0 ? 64 : mps_in;
    _net.mps_out = mps_out == 0 ? 64 : mps_out;
    memcpy(_net.mac, mac, 6);
    _net.mtu = mtu == 0 ? 1500 : mtu;
    slog("bsp_usb: net attached addr=%u mac=%02x:%02x:%02x:%02x:%02x:%02x "
            "ep_in=%02x ep_out=%02x mtu=%u\n", dev->addr,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            ep_in, ep_out, _net.mtu);
    return 0;
}

void bsp_usb_net_detach(bsp_usb_dev_t* dev) {
    if (!_net.claimed || _net.dev != dev) {
        return;
    }
    slog("bsp_usb: net detached addr=%u\n", _net.dev->addr);
    memset(&_net, 0, sizeof(_net));
}

int bsp_usb_net_cntl(vdevice_t* vdev, int from_pid, int cmd,
        proto_t* in, proto_t* out) {
    (void)vdev;
    (void)from_pid;

    switch (cmd) {
    case USBNET_CMD_INFO:
        PF->addi(out, _net.claimed ? 1 : 0);
        PF->add(out, _net.mac, sizeof(_net.mac));
        PF->addi(out, _net.mtu);
        return 0;
    case USBNET_CMD_POLL:
        if (_net.claimed) {
            net_rx_drain(2);
        }
        PF->addi(out, _net.rx_count);
        PF->addi(out, _net.claimed ? 1 : 0);
        return 0;
    case USBNET_CMD_RX:
        if (!_net.claimed) {
            return 0;
        }
        if (_net.rx_count == 0) {
            net_rx_drain(1);
        }
        if (_net.rx_count == 0) {
            return 0; /* empty blob: no frame pending */
        }
        PF->add(out, _net.rx_buf[_net.rx_head], _net.rx_len[_net.rx_head]);
        _net.rx_head = (_net.rx_head + 1) % NET_RX_SLOTS;
        _net.rx_count--;
        return 0;
    case USBNET_CMD_TX: {
        int32_t sz = 0;
        void* data = proto_read(in, &sz);
        if (!_net.claimed || data == NULL || sz < 14 ||
                (uint32_t)sz > NET_FRAME_MAX) {
            return -1;
        }
        return net_tx((const uint8_t*)data, (uint32_t)sz);
    }
    default:
        return -1;
    }
}
