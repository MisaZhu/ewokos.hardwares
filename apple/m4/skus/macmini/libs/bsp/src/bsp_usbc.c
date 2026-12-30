/*
 * bsp_usbc.c - M4 back USB-C port bring-up (SN201202X + ATC0/1/3 + DWC3).
 */
#include <bsp/bsp_usbc.h>
#include <bsp/dwc3.h>
#include <bsp/bsp_usbpd.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <stdbool.h>

static const uint8_t atc_idx[BSP_USBPD_PORTS] = { 0, 1, 3 };
static const uint64_t dwc3_phys[BSP_USBPD_PORTS] = {
    0x402280000ULL, 0x40a280000ULL, 0x41a280000ULL
};
static const uint64_t dwc3_va[BSP_USBPD_PORTS] = {
    0x5f000000ULL, 0x5f010000ULL, 0x5f020000ULL
};
static bool mapped[BSP_USBPD_PORTS];
extern int bsp_usb_pd_port_flip(int pd_port);
extern int bsp_usb_reorient_pd_port(int pd_port, int flip);
extern int bsp_usb_atc_owned_by_display(int atc_idx);

static uint32_t _last_status[BSP_USBPD_PORTS];
static int _applied_flip[BSP_USBPD_PORTS] = { -1, -1, -1 };
static bool _role_swap_tried[BSP_USBPD_PORTS];
static bool _power_swap_tried[BSP_USBPD_PORTS];
static bool _usbw_sent[BSP_USBPD_PORTS];
static bool _s0_done[BSP_USBPD_PORTS];
static uint64_t _plug_since[BSP_USBPD_PORTS];
static bool _last_oc[BSP_USBPD_PORTS];
#define USBC_ATTACH_DEBOUNCE_NS 500000000ULL

static inline uint64_t usbc_now_ns(void) {
    uint64_t t = 0;
    kernel_tic_nsec(&t);
    return t;
}

void bsp_usbc_poll(void) {
    for (int p = 0; p < BSP_USBPD_PORTS; p++) {
        bsp_usbpd_port_t st;
        memset(&st, 0, sizeof(st));
        if (bsp_usbpd_probe(p, &st) != 0 || !st.ok)
            continue;
        if (!_s0_done[p] || st.system_power_state != 0) {
            int sr = bsp_usbpd_boot_s0(st.usid);
            slog("usbc: %s boot S0 rc=%d\n", st.label, sr);
            if (sr == 0)
                _s0_done[p] = true;
            memset(&st, 0, sizeof(st));
            if (bsp_usbpd_probe(p, &st) != 0 || !st.ok)
                continue;
        }
        uint32_t mask = BSP_USBPD_STATUS_PLUG | BSP_USBPD_STATUS_FLIP |
                        BSP_USBPD_STATUS_PORTROLE | BSP_USBPD_STATUS_DATAROLE;
        bool oc = (st.status & BSP_USBPD_STATUS_OVERCURRENT) != 0;
        if (oc && !_last_oc[p])
            slog("usbc: %s OVERCURRENT status=%08x\n", st.label, st.status);
        _last_oc[p] = oc;
        uint32_t cur = st.status & mask;
        if (cur != _last_status[p]) {
            _last_status[p] = cur;
            slog("usbc: %s plug=%d flip=%d host=%d pr=%d dp=%d pin=%u hpd=%d usb3=%d usb4=%d\n",
                    st.label,
                    (st.status & BSP_USBPD_STATUS_PLUG) != 0,
                    (st.status & BSP_USBPD_STATUS_FLIP) != 0,
                    (st.status & BSP_USBPD_STATUS_DATAROLE) != 0,
                    (st.status & BSP_USBPD_STATUS_PORTROLE) != 0,
                    (st.data_status & BSP_USBPD_DATA_DP) != 0,
                    BSP_USBPD_DP_PIN_ASSIGN(st.data_status),
                    (st.data_status & BSP_USBPD_DATA_HPD_LEVEL) != 0,
                    (st.data_status & BSP_USBPD_DATA_USB3) != 0,
                    (st.data_status & BSP_USBPD_DATA_USB4) != 0);
        }
        int flip = (st.status & BSP_USBPD_STATUS_FLIP) ? 1 : 0;
        int atc_idx = p == 0 ? 0 : (p == 1 ? 1 : 3);
        int disp_owned = bsp_usb_atc_owned_by_display(atc_idx);
        if (_applied_flip[p] < 0)
            _applied_flip[p] = bsp_usb_pd_port_flip(p);
        int plugged_now = (st.status & BSP_USBPD_STATUS_PLUG) != 0;
        if (plugged_now && !disp_owned && flip != _applied_flip[p]) {
            int rr = bsp_usb_reorient_pd_port(p, flip);
            slog("usbc: %s flip=%d reorient rc=%d\n", st.label, flip, rr);
            if (rr == 0)
                _applied_flip[p] = flip;
        } else if (plugged_now && disp_owned) {
            _applied_flip[p] = flip;
        }
        if (!(st.status & BSP_USBPD_STATUS_PLUG)) {
            _plug_since[p] = 0;
            _role_swap_tried[p] = false;
            _power_swap_tried[p] = false;
            _usbw_sent[p] = false;
            _applied_flip[p] = bsp_usb_pd_port_flip(p);
            continue;
        }
        uint64_t now = usbc_now_ns();
        if (_plug_since[p] == 0)
            _plug_since[p] = now;
        if (now - _plug_since[p] < USBC_ATTACH_DEBOUNCE_NS)
            continue;
        int host = (st.status & BSP_USBPD_STATUS_DATAROLE) != 0;
        if (!host && !_role_swap_tried[p]) {
            int r = bsp_usbpd_set_data_role(st.usid, 1);
            slog("usbc: %s host role swap rc=%d\n", st.label, r);
            if (r == 0) {
                _role_swap_tried[p] = true;
                host = 1;
            }
        }
        if (!(st.status & BSP_USBPD_STATUS_PORTROLE) && !_power_swap_tried[p]) {
            int r = bsp_usbpd_set_power_role(st.usid, 1);
            slog("usbc: %s source role swap rc=%d\n", st.label, r);
            if (r == 0)
                _power_swap_tried[p] = true;
        }
        if (host && !_usbw_sent[p]) {
            int r = bsp_usbpd_usbw(st.usid, 0x00);
            slog("usbc: %s USBw 0 rc=%d\n", st.label, r);
            if (r == 0)
                _usbw_sent[p] = true;
        }
    }
}

static int ensure_mapped(int port_index) {
    if (port_index < 0 || port_index >= BSP_USBPD_PORTS)
        return -1;
    if (mapped[port_index])
        return 0;
    if (syscall3(SYS_MEM_MAP, dwc3_va[port_index], dwc3_phys[port_index],
            0x10000u) != dwc3_va[port_index]) {
        slog("usbc: map port%d dwc3 failed\n", port_index);
        return -1;
    }
    mapped[port_index] = true;
    return 0;
}

int bsp_usbc_prepare(int port_index, int flipped) {
    if (ensure_mapped(port_index) != 0)
        return -1;
    int atc = atc_idx[port_index];
    int r = bsp_usb_atc_owned_by_display(atc) ?
            dwc3_host_prepare_atc_usb2(atc, port_index, dwc3_va[port_index]) :
            dwc3_host_prepare_atc(atc, port_index,
                    dwc3_va[port_index], flipped ? 1 : 0);
    if (r != 0) {
        slog("usbc: port%d ATC%d host prepare failed\n",
                port_index, atc_idx[port_index]);
        return -2;
    }
    return 0;
}

uint32_t bsp_usbc_dwc3_id(int port_index) {
    if (ensure_mapped(port_index) != 0)
        return 0;
    volatile uint32_t* p = (volatile uint32_t*)(uintptr_t)(dwc3_va[port_index] + 0xc120u);
    return *p;
}

uint32_t bsp_usbc_xhci_cap(int port_index) {
    if (ensure_mapped(port_index) != 0)
        return 0;
    volatile uint32_t* p = (volatile uint32_t*)(uintptr_t)dwc3_va[port_index];
    return *p;
}
