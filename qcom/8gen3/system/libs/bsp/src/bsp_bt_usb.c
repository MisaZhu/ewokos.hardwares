/* Q8B USB Bluetooth client. HCI/DFU lives in usbhostd (bsp_usbbt.c).
 * Uses the same USBHCI IPC transport as the x86 BSP.  Selected by the
 * bsp_bt.c dispatcher when usbhostd has a QCA USB Bluetooth function
 * claimed (q8b variant); the TW220 variant uses bsp_bt_uart.c instead. */
#include <bt/bsp_bt.h>
#include "bsp_bt_backends.h"
#include <ewoksys/vdevice.h>
#include <ewoksys/usbhci.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/proto.h>
#include <string.h>
#include <unistd.h>

/* Current boot RAMFS uses /dev/usb0; older Q8B images use /dev/hid0. */
#define BT_USB_NODE "/dev/usb0"
/* bytes pulled per USBHCI_CMD_RECV round-trip */
#define BT_RECV_CHUNK 512

static int _usb_pid = -1;
static uint8_t _rx[BT_RECV_CHUNK];
static int _rx_len = 0; /* valid bytes in _rx */
static int _rx_pos = 0; /* next unread byte */

/* PCIe4 owns the combo module's shared power/reset sequence.  The WLAN
 * daemon must finish WCN attach/start and publish a real MAC before btd asks
 * usbhostd to set up the Bluetooth function; otherwise BT setup can race
 * the WLAN cold power cycle and leave either endpoint in a half-reset state. */
static int wlan_ready(void) {
    int pid = dev_get_pid("/dev/wl0");
    proto_t in, out;
    int32_t size = 0;
    const uint8_t *mac;
    int ready = 0;

    if (pid < 0)
        return 0;
    PF->init(&in);
    PF->init(&out);
    if (dev_cntl_by_pid(pid, 0, &in, &out) == 0) {
        mac = (const uint8_t *)proto_read(&out, &size);
        if (mac != NULL && size >= 6) {
            for (int i = 0; i < 6; i++) {
                if (mac[i] != 0 && mac[i] != 0xff) {
                    ready = 1;
                    break;
                }
            }
        }
    }
    PF->clear(&in);
    PF->clear(&out);
    return ready;
}

static int usb_pid(void) {
    if (_usb_pid < 0) {
        _usb_pid = dev_get_pid(BT_USB_NODE);
        if (_usb_pid < 0) {
            _usb_pid = dev_get_pid("/dev/hid0");
        }
    }
    return _usb_pid;
}

/* one USBHCI_CMD_* round-trip; returns the dev_cntl status */
static int bt_cntl(int cmd, proto_t* in, proto_t* out) {
    int pid = usb_pid();
    if (pid < 0) {
        return -1;
    }
    return dev_cntl_by_pid(pid, cmd, in, out);
}

/* Board-variant probe for the dispatcher: 1 only when usbhostd answers
 * USBHCI_CMD_INFO with a claimed QCA USB Bluetooth function.  An absent
 * or non-USBHCI host (old usbhostd, TW220 without a QCA USB device) reads
 * as 0 so the dispatcher falls back to the UART backend. */
int bsp_bt_usb_claimed(void) {
    proto_t in, out;
    int claimed = 0;

    if (usb_pid() < 0) {
        return 0;
    }
    PF->init(&in);
    PF->init(&out);
    if (bt_cntl(USBHCI_CMD_INFO, &in, &out) == 0) {
        claimed = proto_read_int(&out);
    }
    PF->clear(&in);
    PF->clear(&out);
    return claimed;
}

int bsp_bt_usb_init(bool recovery) {
    proto_t in, out;

    if (!wlan_ready()) {
        /* btd's normal retry loop calls us again every three seconds. Keep
         * the shared USB Bluetooth function untouched until Wi-Fi has a
         * valid controller identity and is past its cold-start sequence. */
        return -1;
    }

    if (recovery) {
        /* usbhostd may have been restarted; resolve again */
        _usb_pid = -1;
    }
    if (usb_pid() < 0) {
        return -1;
    }

    /* ask the host side to (re)run the firmware setup when the adapter
       was claimed but is not operational yet; a no-op while up */
    PF->init(&in);
    PF->init(&out);
    (void)bt_cntl(USBHCI_CMD_SETUP, &in, &out);
    PF->clear(&in);
    PF->clear(&out);

    PF->init(&in);
    PF->init(&out);
    if (bt_cntl(USBHCI_CMD_INFO, &in, &out) != 0) {
        PF->clear(&in);
        PF->clear(&out);
        return -1;
    }
    int claimed = proto_read_int(&out);
    int ready = proto_read_int(&out);
    PF->clear(&in);
    PF->clear(&out);
    if (!claimed || !ready) {
        return -1;
    }

    _rx_len = _rx_pos = 0;
    (void)bsp_bt_usb_flush();
    return 0;
}

void bsp_bt_usb_power_off(void) {
    /* the adapter stays claimed by usbhostd; only drop the local state so
       the next init re-runs the setup handshake */
    _rx_len = _rx_pos = 0;
}

int bsp_bt_usb_send(uint8_t pkt_type, const uint8_t* data, size_t len) {
    proto_t in, out;
    int ret;

    if (data == NULL || len == 0) {
        return -1;
    }
    PF->init(&in)->addi(&in, pkt_type);
    PF->add(&in, (void*)data, (uint32_t)len);
    PF->init(&out);
    ret = bt_cntl(USBHCI_CMD_SEND, &in, &out);
    PF->clear(&in);
    PF->clear(&out);
    return ret;
}

/* refill the local buffer from the host-side H4 ring */
static int bt_refill(void) {
    proto_t in, out;
    /* An empty IPC reply must not keep an exhausted buffer looking ready. */
    _rx_len = _rx_pos = 0;

    PF->init(&in)->addi(&in, BT_RECV_CHUNK);
    PF->init(&out);
    if (bt_cntl(USBHCI_CMD_RECV, &in, &out) != 0) {
        PF->clear(&in);
        PF->clear(&out);
        _rx_len = _rx_pos = 0;
        _usb_pid = -1; /* host may be gone; re-resolve next time */
        return -1;
    }
    PF->clear(&in);

    int32_t sz = 0;
    void* data = proto_read(&out, &sz);
    if (data != NULL && sz > 0) {
        if (sz > BT_RECV_CHUNK) {
            sz = BT_RECV_CHUNK;
        }
        memcpy(_rx, data, (uint32_t)sz);
        _rx_len = sz;
        _rx_pos = 0;
    }
    PF->clear(&out);
    return _rx_len > 0 ? 0 : -1;
}

int bsp_bt_usb_recv(uint32_t timeout_ms) {
    uint64_t deadline = kernel_tic_ms(0) + timeout_ms;

    for (;;) {
        if (_rx_pos < _rx_len) {
            return _rx[_rx_pos++];
        }
        if (bt_refill() == 0) {
            continue;
        }
        if (timeout_ms == 0 || kernel_tic_ms(0) >= deadline) {
            return -1;
        }
        usleep(1000);
    }
}

/* The USB shim's H4 stream comes from usbhostd over an IPC round-trip, so
   there is no local IRQ line to arm; btd's bt_loop keeps its historical
   usleep cadence here. Wiring an event-driven path would mean usbhostd
   publishing a wake token, not a bsp_bt-local change. */
int bsp_bt_usb_wait_readable(uint32_t timeout_ms) {
    (void)timeout_ms;
    return -1;
}

int bsp_bt_usb_flush(void) {
    proto_t in, out;
    int dropped = _rx_len - _rx_pos;

    _rx_len = _rx_pos = 0;
    PF->init(&in);
    PF->init(&out);
    (void)bt_cntl(USBHCI_CMD_FLUSH, &in, &out);
    PF->clear(&in);
    PF->clear(&out);
    return dropped;
}

void bsp_bt_usb_firmware(const uint8_t** data, uint32_t* len) {
    /* the QCA USB DFU setup is usbhostd's job (bsp_usbbt.c), btd's
       Broadcom patchram path stays unused on this machine */
    *data = NULL;
    *len = 0;
}

void bsp_bt_usb_diag_str(char* buf, size_t size) {
    proto_t in, out;

    if (size == 0) {
        return;
    }
    buf[0] = 0;
    PF->init(&in);
    PF->init(&out);
    if (bt_cntl(USBHCI_CMD_DIAG, &in, &out) == 0) {
        int32_t sz = 0;
        const char* s = (const char*)proto_read(&out, &sz);
        if (s != NULL && sz > 0) {
            strncpy(buf, s, size - 1);
            buf[size - 1] = 0;
        }
    }
    PF->clear(&in);
    PF->clear(&out);
}
