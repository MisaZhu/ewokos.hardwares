#ifndef __ORIN_XHCI_H
#define __ORIN_XHCI_H

/*
 * Polled xHCI host controller driver for the Tegra234 XUSB host core.
 *
 * The XUSB block exposes a standard xHCI register file.  bsp_xusb brings the
 * power/clocks/padctl/FPCI up via BPMP for the UEFI-inherited controller;
 * EwokOS takes ownership with HCRST and drains events by polling (no IRQ
 * registration yet).
 *
 * The caller drains the event ring from its main loop.  Interrupt-IN
 * endpoints do not need software NAK pacing - the controller schedules the
 * periodic transactions in hardware and only posts a transfer event when a
 * TD actually completes.
 *
 * Rings, contexts and transfer buffers come from EwokOS's uncached sys_dma
 * pool.  UEFI already used this controller for its own USB stack, so the
 * DMA stream state is inherited and controller addresses equal CPU physical
 * addresses (hardware-verified assumption; revisit if transfers fault).
 */

#include <stdint.h>
#include <stdbool.h>
#include <ewoksys/ewokdef.h>
#include <usb/usb_defs.h>
#include <ewoksys/usbmsc.h>

#define XHCI_MAX_CONTROLLERS 3
#define XHCI_MAX_PORTS      8
#define XHCI_MAX_SLOTS      16
#define XHCI_MAX_EPS        32   /* device context entries (DCI 0..31) */

/* xHCI/USB speed IDs (PORTSC.PS and slot context speed field) */
#define XHCI_SPEED_FULL     1
#define XHCI_SPEED_LOW      2
#define XHCI_SPEED_HIGH     3
#define XHCI_SPEED_SUPER    4
#define XHCI_SPEED_SUPER_PLUS 5

typedef struct xhci_hc xhci_hc_t;

/* per-endpoint transfer state (one in-flight TD at a time, except
   isochronous IN endpoints which keep ISOC_TDS TDs in flight) */
typedef struct {
	bool     open;
	bool     in_flight;
	bool     done;
	uint8_t  comp_code;
	uint32_t xfer_len;      /* bytes actually transferred when done */
	uint16_t mps;
	uint32_t buf_len;       /* posted TD length */
	uint64_t td_last_phys;  /* bus addr of the event-generating TRB */
	uint32_t short_left;    /* residue latched from a mid-TD short packet */
	/* transfer ring */
	uint64_t ring_phys;
	uint32_t* ring;
	uint32_t enq;
	uint32_t cycle;
	/* DMA data buffer for interrupt IN / bulk bounce */
	uint64_t data_phys;
	uint8_t* data;
	uint32_t buf_cap;
	uint64_t armed_ms;
	/* isochronous IN: multi-TD ring state (NULL unless isoc) */
	struct xhci_isoc* isoc;
} xhci_ep_t;

typedef struct xhci_dev {
	bool     used;
	xhci_hc_t* hc;
	uint8_t  slot_id;
	uint8_t  speed;         /* XHCI_SPEED_* */
	uint8_t  root_port;     /* 1-based root hub port */
	uint32_t route;         /* xHCI route string */
	uint8_t  depth;         /* 0 = attached to root port */
	uint16_t mps0;          /* current EP0 max packet size, in bytes */
	/* TT info for LS/FS devices behind a HS hub */
	uint8_t  tt_slot;
	uint8_t  tt_port;
	void*    arena;         /* per-device DMA arena (xhci.c internal) */
	/* contexts */
	uint64_t dev_ctx_phys;
	uint8_t* dev_ctx;
	uint64_t in_ctx_phys;
	uint8_t* in_ctx;
	xhci_ep_t eps[XHCI_MAX_EPS]; /* indexed by DCI, [1] = EP0 */
	void*    video;         /* claimed video DMA region (isoc), or NULL */
} xhci_dev_t;

struct xhci_hc {
	bool     present;
	/*
	 * Sticky: USBSTS reported HSE/HCE, the controller is dead until the
	 * whole daemon restarts. Every entry point turns into a no-op so the
	 * poll loop stops burning time on a controller that will never answer.
	 */
	bool     failed;
	int      id;            /* controller index */
	ewokos_addr_t base;     /* capability register base (virtual) */
	ewokos_addr_t op;       /* operational registers */
	ewokos_addr_t rt;       /* runtime registers */
	ewokos_addr_t db;       /* doorbell array */
	uint32_t csz;           /* context stride: 32 or 64 bytes */
	uint32_t max_slots;
	uint32_t num_ports;
	/* DCBAA */
	uint64_t dcbaa_phys;
	uint64_t* dcbaa;
	/* command ring */
	uint64_t cmd_phys;
	uint32_t* cmd;
	uint32_t cmd_enq;
	uint32_t cmd_cycle;
	/* event ring: one segment */
	uint64_t evt_phys;
	uint32_t* evt;
	uint32_t evt_deq;
	uint32_t evt_cycle;
	uint64_t erst_phys;
	/* pending command completion */
	bool     cmd_done;
	uint64_t cmd_trb_phys;
	uint8_t  cmd_code;
	uint8_t  cmd_slot;
	/* root port connect-status-change latch, bit(port-1) */
	uint32_t port_change;
	/* root ports whose previous attach failed and need a real SS reset */
	uint32_t port_retry_mask;
	/* slot id -> device backref for event routing */
	xhci_dev_t* slot_dev[XHCI_MAX_SLOTS + 1];
};

/* USB setup packet comes from the shared usb_defs.h (usb_setup_pkt_t) */

/*
 * DMA pool. All "phys" values are controller-visible physical addresses.
 */
int   xhci_dma_init(void);
void xhci_get_wait_stats(usbmsc_stats_t* stats);

/* controller */
int  xhci_init(xhci_hc_t* hc, int id, ewokos_addr_t cap_base);
/* Enable the xHCI interrupter after the platform has registered its IRQ
   handler. The handler must only wake/mark the owner; event-ring draining is
   still performed by xhci_process_events() in the owner thread. */
void xhci_irq_enable(xhci_hc_t* hc);
void xhci_process_events(xhci_hc_t* hc);

/* root ports (1-based) */
uint32_t xhci_port_status(xhci_hc_t* hc, int port);
bool xhci_port_connected(xhci_hc_t* hc, int port);
/* reset+enable; returns XHCI_SPEED_* or <0 */
int  xhci_port_reset(xhci_hc_t* hc, int port);
/* fetch-and-clear the connect change latch (CSC bits seen by event/poll) */
uint32_t xhci_port_take_changes(xhci_hc_t* hc);

/* device lifecycle */
int  xhci_device_attach(xhci_hc_t* hc, int root_port, int speed,
		const xhci_dev_t* parent_hub, int hub_port, xhci_dev_t* dev);
void xhci_device_detach(xhci_dev_t* dev);
/* update EP0 MPS after reading the device descriptor */
int  xhci_update_mps0(xhci_dev_t* dev, uint8_t mps0);
/* mark the slot as a hub (needed before addressing children behind it) */
int  xhci_configure_hub(xhci_dev_t* dev, int num_ports,
        uint8_t tt_think_time, bool multi_tt);

/* transfers */
int  xhci_control_xfer(xhci_dev_t* dev, const usb_setup_pkt_t* setup,
		void* data, bool dir_in);
/* open an interrupt-IN endpoint (bEndpointAddress with 0x80 set) */
int  xhci_int_in_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps,
		uint8_t bInterval);
/* non-blocking: >0 data bytes copied, 0 pending, <0 error */
int  xhci_int_in_poll(xhci_dev_t* dev, uint8_t ep_addr, void* buf, int size);

int  xhci_bulk_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps);
int  xhci_bulk_xfer(xhci_dev_t* dev, uint8_t ep_addr, void* data,
		uint32_t len, bool dir_in, uint32_t timeout_ms);
/* Single-TD transfer directly from/to caller-owned DMA memory at data_phys
 * (64KB-boundary safe, caller owns cache maintenance). */
int   xhci_bulk_xfer_dma(xhci_dev_t* dev, uint8_t ep_addr, void* data,
		uint64_t data_phys, uint32_t len, bool dir_in, uint32_t timeout_ms);
/* Cooperative hook called between direct bulk chunks so the policy layer can
 * pump HID input and let consumers run during long mass-storage transfers. */
void xhci_set_yield_hook(void (*fn)(void));

/* isochronous IN (UVC video). mps is the FULL wMaxPacketSize including
   the HS additional-transactions bits; bInterval is the raw descriptor
   value. Re-calling on an open endpoint reconfigures it (alt-setting
   change). poll returns >0 bytes of one completed packet, 0 when none
   is ready, <0 on error. close drops the endpoint and frees the video
   DMA region. */
int  xhci_isoc_in_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps,
		uint8_t bInterval);
int  xhci_isoc_in_poll(xhci_dev_t* dev, uint8_t ep_addr, void* buf, int size);
void xhci_isoc_in_close(xhci_dev_t* dev, uint8_t ep_addr);

#endif /* __ORIN_XHCI_H */
