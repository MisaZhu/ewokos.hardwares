/* QCOM8GEN3 PCIe host-bus owner.
 *
 * This process is the only user-space component allowed to power, train or
 * enumerate PCIe4.  Endpoint drivers receive an immutable snapshot through
 * /dev/pcie0 and map their assigned BARs using the physical address in that
 * snapshot.  Keeping ECAM and root-port writes here prevents one endpoint
 * driver from changing link parameters underneath another endpoint.
 */
#include <bsp/pcie.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>
#include <ewoksys/proto.h>
#include <ewoksys/sys.h>
#include <ewoksys/vdevice.h>
#include <stdint.h>
#include <string.h>

#define PCIE_MAX_DEVICES 32

static qcom8gen3_pcie_device_t devices[PCIE_MAX_DEVICES];
static int device_count;
static ewokos_addr_t wlan_msi_sink;
static int eth_tried;
static int eth_status = -1;

static int enable_eth(void) {
	if (eth_tried)
		return eth_status;
	eth_tried = 1;
	klog("qcom8gen3 pcied: on-demand PCIe3A Ethernet power-on\n");
	if (qcom8gen3_pcie_power_on(QCOM8GEN3_PCIE3A, 3) != 0) {
		klog("qcom8gen3 pcied: PCIe3A power-on failed\n");
		return eth_status;
	}
	int n = qcom8gen3_pcie_probe(QCOM8GEN3_PCIE3A, devices + device_count,
			PCIE_MAX_DEVICES - (size_t)device_count,
			QCOM8GEN3_PCIE_ENABLE_MEMORY | QCOM8GEN3_PCIE_ENABLE_MASTER |
			QCOM8GEN3_PCIE_DISABLE_ASPM | QCOM8GEN3_PCIE_ASSIGN_RESOURCES);
	if (n <= 0) {
		klog("qcom8gen3 pcied: PCIe3A probe failed=%d\n", n);
		return eth_status;
	}
	int found = 0;
	for (int i = device_count; i < device_count + n; i++) {
		qcom8gen3_pcie_device_t *d = &devices[i];
		klog("qcom8gen3 pcied: eth fn[%d] %02x:%02x.%u %04x:%04x class=%06x\n",
				i, d->bus, d->device, d->function,
				d->vendor_id, d->device_id, d->class_code);
		if (d->vendor_id == 0x1179 && d->device_id == 0x0220)
			found++;
	}
	device_count += n;
	eth_status = found ? 0 : -1;
	klog("qcom8gen3 pcied: PCIe3A probe appended=%d ethernet_pf=%d\n", n, found);
	return eth_status;
}

static int vpd_hex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int log_vpd_mac_keyword(const uint8_t *vpd, size_t bytes,
        uint8_t mac_out[6]) {
    /* Several PCI VPD producers use the standard RO keyword "NA" for a
     * network address. It is normally twelve ASCII hex digits, although a
     * few cards store the six octets directly. */
    for (size_t i = 0; i + 3 <= bytes; i++) {
        if (vpd[i] != 'N' || vpd[i + 1] != 'A')
            continue;
        unsigned len = vpd[i + 2];
        uint8_t mac[6];
        if (len == 12 && i + 3 + len <= bytes) {
            int valid = 1;
            for (unsigned octet = 0; octet < 6; octet++) {
                int hi = vpd_hex((char)vpd[i + 3 + octet * 2]);
                int lo = vpd_hex((char)vpd[i + 3 + octet * 2 + 1]);
                if (hi < 0 || lo < 0) { valid = 0; break; }
                mac[octet] = (uint8_t)((hi << 4) | lo);
            }
            if (!valid) continue;
        } else if (len == 6 && i + 3 + len <= bytes) {
            memcpy(mac, vpd + i + 3, 6);
        } else {
            continue;
        }
        if ((mac[0] & 1u) || !(mac[0] | mac[1] | mac[2] | mac[3] |
                mac[4] | mac[5]))
            continue;
        memcpy(mac_out, mac, 6);
        slog("qcom8gen3 pcied: WLAN PCI VPD NA MAC=%02x:%02x:%02x:%02x:%02x:%02x\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        return 1;
    }
    return 0;
}

static int log_vpd_mac_strings(const uint8_t *vpd, size_t bytes,
        uint8_t mac_out[6]) {
    for (size_t i = 0; i + 17 <= bytes; i++) {
        uint8_t mac[6];
        int valid = 1;
        for (unsigned octet = 0; octet < 6; octet++) {
            int hi = vpd_hex((char)vpd[i + octet * 3]);
            int lo = vpd_hex((char)vpd[i + octet * 3 + 1]);
            if (hi < 0 || lo < 0 || (octet != 5 && vpd[i + octet * 3 + 2] != ':')) {
                valid = 0;
                break;
            }
            mac[octet] = (uint8_t)((hi << 4) | lo);
        }
        if (valid && (mac[0] & 1u) == 0 && (mac[0] | mac[1] | mac[2] |
                mac[3] | mac[4] | mac[5])) {
            slog("qcom8gen3 pcied: WLAN PCI VPD MAC text=%02x:%02x:%02x:%02x:%02x:%02x\n",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            memcpy(mac_out, mac, 6);
            return 1;
        }
    }
    return 0;
}

static void log_wlan_vpd(qcom8gen3_pcie_device_t *d) {
    uint8_t vpd[256];
	if (!qcom8gen3_pcie_is_wlan(d))
		return;
	int ret = qcom8gen3_pcie_read_vpd(d, 0, vpd, sizeof(vpd));
	if (ret == -2) {
		slog("qcom8gen3 pcied: WLAN PCI VPD capability absent\n");
		return;
	}
	if (ret) {
		slog("qcom8gen3 pcied: WLAN PCI VPD read failed=%d\n", ret);
		return;
	}
    d->vpd_mac_valid = log_vpd_mac_keyword(vpd, sizeof(vpd), d->vpd_mac) ||
        log_vpd_mac_strings(vpd, sizeof(vpd), d->vpd_mac);
    slog("qcom8gen3 pcied: WLAN PCI VPD[0..255]:\n");
    for (unsigned off = 0; off < sizeof(vpd); off += 16) {
		slog("qcom8gen3 pcied:   %03x:", off);
		for (unsigned i = 0; i < 16; i++)
			slog(" %02x", vpd[off + i]);
		slog("\n");
	}
}

static int pcie_dcntl(vdevice_t *dev, int from_pid, int cmd,
        proto_t *in, proto_t *ret, void *p) {
    int index;
    (void)dev;
    (void)from_pid;
    (void)p;

    if (cmd == QCOM8GEN3_PCIE_CMD_ENABLE_ETH)
        return enable_eth();

    if (cmd == QCOM8GEN3_PCIE_CMD_PREPARE_WLAN_DMA) {
        for (int i = 0; i < device_count; i++) {
            qcom8gen3_pcie_device_t *d = &devices[i];
            if (!qcom8gen3_pcie_is_wlan(d))
                continue;
            /* Retain this page for the lifetime of the bus, including WLAN
             * process exit/retry. No endpoint can choose an arbitrary target. */
            if (!wlan_msi_sink)
                wlan_msi_sink = dma_alloc(0x4000);
            if (!wlan_msi_sink)
                return -1;
            uint64_t pa = dma_phy_addr(wlan_msi_sink);
            return pa ? qcom8gen3_pcie_prepare_wlan_dma(d, pa) : -1;
        }
        return -1;
    }

    if (cmd == QCOM8GEN3_PCIE_CMD_GET_COUNT) {
        PF->addi(ret, device_count);
        return 0;
    }
    if (cmd == QCOM8GEN3_PCIE_CMD_GET_DEVICE) {
        if (!in || !ret)
            return -1;
        index = proto_read_int(in);
        if (index < 0 || index >= device_count)
            return -1;
        PF->add(ret, &devices[index], sizeof(devices[index]));
        return 0;
    }
    return -1;
}

int main(int argc, char **argv) {
    const char *node = argc > 1 ? argv[1] : QCOM8GEN3_PCIE_SERVICE_NODE;
    vdevice_t dev;
    int ethernet_pf = 0;
    int wifi = 0;

    /* Several QCOM8GEN3 init profiles are usable after switchroot.  The boot
     * initramfs normally owns /dev/pcie0 already, so a profile that lists
     * pcied again must not reset a live WCN6855 link or publish a second
     * snapshot. */
    if (dev_get_pid(node) >= 0) {
        slog("qcom8gen3 pcied: %s already owned, skipping duplicate power-on\n", node);
        return 0;
    }

    slog("qcom8gen3 pcied: start, entering PCIe3A/PCIe4 power-on/probe\n");

    /* The WCN6855 is invisible until the E-key rail, radio enables, PHY rails,
     * root complex and link are brought up.  Do this before any ECAM walk so
     * the service cannot accidentally publish a cold PCIe4 endpoint.  The
     * power call is deliberately kept separate from qcom8gen3_pcie_probe(): this
     * makes the ownership boundary explicit and lets probe reject ECAM when
     * link training did not complete. */
    int pcie4_ready = qcom8gen3_pcie_power_on(QCOM8GEN3_PCIE4, 2) == 0;
    if (pcie4_ready)
        slog("qcom8gen3 pcied: PCIe4 power-on complete, probing ECAM after endpoint power\n");
    else
        slog("qcom8gen3 pcied: PCIe4 power-on failed; PCIe4 ECAM will remain blocked\n");

    /* PCIe3A carries the optional QPS615/Ethernet hierarchy.  Do not power it
     * while this service is establishing the WLAN snapshot: its reset/I2C
     * sequence can block indefinitely when the switch is absent or held in
     * reset, leaving /dev/pcie0 unpublished and preventing Wi-Fi from using a
     * successfully trained PCIe4 link.  Ethernet has no active QCOM8GEN3 client in
     * the current profile; a future Ethernet owner can request PCIe3A through
     * a separate, bounded bring-up path. */
    slog("qcom8gen3 pcied: PCIe3A optional path deferred; WLAN snapshot isolated\n");

    /* PCIe4 is the boot-critical path: WLAN must be published before any
     * optional switch hierarchy is touched.  On the current QCOM8GEN3 firmware the
     * PCIe3A ECAM window can be advertised as powered while its user mapping
     * is still stale; walking it then raises an EL2 external abort and takes
     * this owner down before WLAN can attach.  Probe PCIe4 first and retain a
     * complete Wi-Fi snapshot even when the optional Ethernet switch is not
     * safe to walk. */
    device_count = 0;
    if (pcie4_ready && device_count < PCIE_MAX_DEVICES) {
        int n = qcom8gen3_pcie_probe(QCOM8GEN3_PCIE4, devices + device_count,
                    PCIE_MAX_DEVICES - (size_t)device_count,
                    QCOM8GEN3_PCIE_ENABLE_MEMORY | QCOM8GEN3_PCIE_ENABLE_MASTER |
                    QCOM8GEN3_PCIE_DISABLE_ASPM | QCOM8GEN3_PCIE_ASSIGN_RESOURCES);
        if (n < 0)
            slog("qcom8gen3 pcied: PCIe4 probe failed; retaining %d firmware device(s)\n",
                    device_count);
        else {
            device_count += n;
            slog("qcom8gen3 pcied: PCIe4 probe complete, appended %d device(s)\n", n);
        }
    }

    /* PCIe2A is the TW220 NVMe host and is scanned here.  PCIe3B remains
     * firmware-managed until a second NVMe slot is present.  PCIe3A is
     * deliberately deferred until its ECAM mapping has a dedicated
     * validation path; a broken optional switch must never prevent the
     * independent WLAN service from coming up. */
    for (enum qcom8gen3_pcie_controller controller = QCOM8GEN3_PCIE2A;
            controller < QCOM8GEN3_PCIE3A && device_count < PCIE_MAX_DEVICES;
            controller++) {
        slog("qcom8gen3 pcied: probing controller %u (NVMe slots)\n",
                (unsigned)controller);
        int n = qcom8gen3_pcie_probe(controller, devices + device_count,
                PCIE_MAX_DEVICES - (size_t)device_count,
                QCOM8GEN3_PCIE_ENABLE_MEMORY | QCOM8GEN3_PCIE_ENABLE_MASTER |
                QCOM8GEN3_PCIE_DISABLE_ASPM |
                QCOM8GEN3_PCIE_ASSIGN_RESOURCES);
        if (n > 0)
            device_count += n;
        else if (n == 0)
            slog("qcom8gen3 pcied: controller %u probe found no device\n",
                    (unsigned)controller);
        else if (n < 0)
            slog("qcom8gen3 pcied: controller %u ECAM unavailable\n", controller);
    }
    /* Keep the final immutable snapshot visible on the serial console while
     * validating the host service, including firmware-managed controllers
     * when PCIe4 link training is unavailable. */
    for (int i = 0; i < device_count; i++) {
        qcom8gen3_pcie_device_t *d = &devices[i];
        slog("qcom8gen3 pcied: fn[%d] pcie%u %02x:%02x.%u %04x:%04x class=%06x sub=%04x:%04x\n",
                i, d->controller, d->bus, d->device, d->function,
                d->vendor_id, d->device_id, d->class_code,
                d->subsystem_vendor, d->subsystem_device);
        if (d->controller == QCOM8GEN3_PCIE3A && d->vendor_id == 0x1179 &&
                d->device_id == 0x0220)
            ethernet_pf++;
        if (qcom8gen3_pcie_is_wlan(d)) {
            wifi++;
            if (d->serial_valid)
                slog("qcom8gen3 pcied: WLAN PCIe serial=%016llx\n",
                        (unsigned long long)d->serial_number);
        }
        log_wlan_vpd(d);
    }
    slog("qcom8gen3 pcied: snapshot ethernet_pf=%d wifi=%d\n",
            ethernet_pf, wifi);
    slog("qcom8gen3 pcied: host service ready, %d device(s)\n", device_count);

    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "QCOM8GEN3 PCIe host bus");
    dev.dev_cntl = pcie_dcntl;
    return device_run(&dev, node, FS_TYPE_CHAR, 0444, false);
}
