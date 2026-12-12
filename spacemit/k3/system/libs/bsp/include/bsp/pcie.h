#ifndef K3_BSP_PCIE_H
#define K3_BSP_PCIE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The PCIe host is owned by /drivers/k3/pcied.  Clients only query the
 * immutable enumeration snapshot through this character device; they never
 * map ECAM or modify PCI configuration space themselves. */
#define K3_PCIE_SERVICE_NODE "/dev/pcie0"
enum {
	K3_PCIE_CMD_GET_COUNT  = 0x50430001,
	K3_PCIE_CMD_GET_DEVICE = 0x50430002,
};

/* Root complexes enabled on the K3 Com260 IFX board (vendor dtb):
 *   port0: pcie@80000000, Gen3 x4, M.2 M-Key slot (NVMe)
 *   port3: pcie@80c00000, Gen3 x1, second M.2 slot
 * port4 (pcie@81000000) carries the RTL8852BE WLAN and is left to Linux. */
enum k3_pcie_port {
	K3_PCIE_PORT0 = 0,
	K3_PCIE_PORT3 = 1,
	K3_PCIE_PORT_COUNT,
};

enum {
	K3_PCIE_POWER_ON         = 1u << 0,
	K3_PCIE_ENABLE_MEMORY    = 1u << 1,
	K3_PCIE_ENABLE_MASTER    = 1u << 2,
	K3_PCIE_DISABLE_ASPM     = 1u << 3,
	K3_PCIE_ASSIGN_RESOURCES = 1u << 4,
};

typedef struct {
	uint8_t  port;              /* enum k3_pcie_port */
	uint8_t  bus;
	uint8_t  device;
	uint8_t  function;
	uint8_t  header_type;
	uint16_t vendor_id;
	uint16_t device_id;
	uint16_t subsystem_vendor;
	uint16_t subsystem_device;
	uint32_t class_code;        /* base << 16 | sub << 8 | prog-if */
	uint8_t  revision;
	uint16_t command;
	uint64_t bar[6];            /* assigned PCI bus addresses */
	uint64_t bar_phys[6];       /* CPU physical address through the RC window */
	uint32_t bar_size[6];
	uint8_t  pcie_cap;          /* offset of PCIe capability, or zero */
	uint8_t  link_speed;
	uint8_t  link_width;
} k3_pcie_device_t;

/* Bring up one root complex (APMU clocks/resets, lane mux, PHY, PERST#,
 * DBI RC setup, iATU, LTSSM).  max_generation is 1..3.  A live link is left
 * intact.  Returns 0 on link-up. */
int k3_pcie_power_on(enum k3_pcie_port port, unsigned max_generation);

/* Enumerate the root port and its direct endpoint.  Returns 0..max, or a
 * negative value when the link is down or a window cannot be mapped. */
int k3_pcie_probe(enum k3_pcie_port port, k3_pcie_device_t *out, size_t max,
		unsigned flags);

/* Map an assigned BAR into a caller-selected virtual address. */
int k3_pcie_map_bar(const k3_pcie_device_t *device, unsigned bar,
		uintptr_t virtual_address, uint32_t size);

/* Read-only client helpers for the pcied service. */
int k3_pcie_service_get_count(void);
int k3_pcie_service_get_device(unsigned index, k3_pcie_device_t *out);

#endif