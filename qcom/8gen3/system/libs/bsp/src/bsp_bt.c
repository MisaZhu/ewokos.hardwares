/* QCOM8GEN3 Bluetooth HCI transport dispatcher.
 *
 * The 8gen3 machines wire the combo chip's Bluetooth function differently
 * per board variant: q8b carries it on USB (claimed by usbhostd at
 * enumeration, DFU/HCI in bsp_usbbt.c, H4 stream over USBHCI IPC), while
 * TW220 carries it on the GENI UART (QUP0 SE2, direct register transport
 * in bsp_bt_uart.c).  There is one shared btd binary, so the transport is
 * picked at runtime, not compile time:
 *
 *   usbhostd reports a claimed QCA USB BT function -> USB backend, always
 *   (a claimed USB function means this board is BT-on-USB; the UART pins
 *   may still answer EDL probes on some modules, but driving them would
 *   fight the USB session over the shared radio).
 *
 *   no claimed USB function -> UART backend (TW220).
 *
 * The choice latches only after a backend's init succeeds, so a USB
 * function that is claimed but not set up yet (WLAN power-sequence gate)
 * keeps retrying USB instead of straying into the UART path; before any
 * success every init re-probes, covering a usbhostd that enumerates the
 * QCA device late.  Both backends keep their own wlan-ready coexistence
 * gate.  bsp_bt_trace_drain stays a direct UART-backend symbol (weak in
 * btd): with the USB backend its ring is simply empty.
 */
#include <bt/bsp_bt.h>
#include "bsp_bt_backends.h"
#include <stdio.h>

enum { BT_MODE_NONE = 0, BT_MODE_USB, BT_MODE_UART };
static int _mode = BT_MODE_NONE;

int bsp_bt_init(bool recovery) {
    if (_mode == BT_MODE_USB)
        return bsp_bt_usb_init(recovery);
    if (_mode == BT_MODE_UART)
        return bsp_bt_uart_init(recovery);

    if (bsp_bt_usb_claimed()) {
        if (bsp_bt_usb_init(recovery) == 0) {
            _mode = BT_MODE_USB;
            return 0;
        }
        return -1; /* claimed but not ready: keep retrying USB only */
    }
    if (bsp_bt_uart_init(recovery) == 0) {
        _mode = BT_MODE_UART;
        return 0;
    }
    return -1;
}

void bsp_bt_power_off(void) {
    if (_mode == BT_MODE_USB)
        bsp_bt_usb_power_off();
    else if (_mode == BT_MODE_UART)
        bsp_bt_uart_power_off();
    /* drop the latch: the next open re-probes the board variant */
    _mode = BT_MODE_NONE;
}

int bsp_bt_send(uint8_t pkt_type, const uint8_t* data, size_t len) {
    if (_mode == BT_MODE_USB)
        return bsp_bt_usb_send(pkt_type, data, len);
    if (_mode == BT_MODE_UART)
        return bsp_bt_uart_send(pkt_type, data, len);
    return -1;
}

int bsp_bt_recv(uint32_t timeout_ms) {
    if (_mode == BT_MODE_USB)
        return bsp_bt_usb_recv(timeout_ms);
    if (_mode == BT_MODE_UART)
        return bsp_bt_uart_recv(timeout_ms);
    return -1;
}

int bsp_bt_wait_readable(uint32_t timeout_ms) {
    if (_mode == BT_MODE_USB)
        return bsp_bt_usb_wait_readable(timeout_ms);
    if (_mode == BT_MODE_UART)
        return bsp_bt_uart_wait_readable(timeout_ms);
    return -1;
}

int bsp_bt_flush(void) {
    if (_mode == BT_MODE_USB)
        return bsp_bt_usb_flush();
    if (_mode == BT_MODE_UART)
        return bsp_bt_uart_flush();
    return 0;
}

void bsp_bt_firmware(const uint8_t** data, uint32_t* len) {
    /* Both backends run their own DFU (usbhostd for USB, bsp_bt_uart for
     * UART); btd's Broadcom patchram path stays unused on this machine. */
    (void)data;
    (void)len;
    *data = NULL;
    *len = 0;
}

void bsp_bt_diag_str(char* buf, size_t size) {
    if (size == 0)
        return;
    if (_mode == BT_MODE_USB) {
        bsp_bt_usb_diag_str(buf, size);
        return;
    }
    if (_mode == BT_MODE_UART) {
        bsp_bt_uart_diag_str(buf, size);
        return;
    }
    snprintf(buf, size, "mode=probe usb_claimed=%d", bsp_bt_usb_claimed());
}