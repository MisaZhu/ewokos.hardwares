/* K3 PCIe host-bus owner.
 *
 * This process is the only user-space component allowed to power, train or
 * enumerate the K3 root complexes.  Endpoint drivers receive an immutable
 * snapshot through /dev/pcie0 and map their assigned BARs using the physical
 * address in that snapshot.  Keeping ECAM and root-port writes here prevents
 * one endpoint driver from changing link parameters underneath another.
 */
#include <bsp/pcie.h>
#include <ewoksys/klog.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <stdint.h>
#include <string.h>

#define PCIE_MAX_DEVICES 16

static k3_pcie_device_t devices[PCIE_MAX_DEVICES];
static int device_count;

static int pcie_dcntl(vdevice_t *dev, int from_pid, int cmd,
		proto_t *in, proto_t *ret, void *p) {
	(void)dev;
	(void)from_pid;
	(void)p;

	if (cmd == K3_PCIE_CMD_GET_COUNT) {
		PF->addi(ret, device_count);
		return 0;
	}
	if (cmd == K3_PCIE_CMD_GET_DEVICE) {
		if (!in || !ret)
			return -1;
		int index = proto_read_int(in);
		if (index < 0 || index >= device_count)
			return -1;
		PF->add(ret, &devices[index], sizeof(devices[index]));
		return 0;
	}
	return -1;
}

int main(int argc, char **argv) {
	const char *node = argc > 1 ? argv[1] : K3_PCIE_SERVICE_NODE;
	vdevice_t dev;

	if (dev_get_pid(node) >= 0) {
		klog("k3 pcied: %s already owned, skipping duplicate power-on\n", node);
		return 0;
	}

	klog("k3 pcied: start, port0(x4)/port3(x1) power-on/probe\n");
	klog("k3 pcied: main enter\n");
	device_count = 0;
	for (unsigned p = 0; p < K3_PCIE_PORT_COUNT; p++) {
		if (k3_pcie_power_on((enum k3_pcie_port)p, 3) != 0) {
			klog("k3 pcied: port%u power-on failed (no device?)\n", p);
			continue;
		}
		int n = k3_pcie_probe((enum k3_pcie_port)p,
				devices + device_count,
				PCIE_MAX_DEVICES - (size_t)device_count,
				K3_PCIE_ENABLE_MEMORY | K3_PCIE_ENABLE_MASTER |
				K3_PCIE_DISABLE_ASPM | K3_PCIE_ASSIGN_RESOURCES);
		if (n > 0) {
			device_count += n;
			klog("k3 pcied: port%u probe appended %d device(s)\n", p, n);
		} else {
			klog("k3 pcied: port%u probe=%d\n", p, n);
		}
	}

	for (int i = 0; i < device_count; i++) {
		k3_pcie_device_t *d = &devices[i];
		klog("k3 pcied: fn[%d] port%u %02x:%02x.%u %04x:%04x class=%06x "
				"gen%u x%u\n", i, d->port, d->bus, d->device, d->function,
				d->vendor_id, d->device_id, d->class_code,
				d->link_speed, d->link_width);
	}
	klog("k3 pcied: host service ready, %d device(s)\n", device_count);

	memset(&dev, 0, sizeof(dev));
	strcpy(dev.desc, "K3 PCIe host bus");
	dev.dev_cntl = pcie_dcntl;
	return device_run(&dev, node, FS_TYPE_CHAR, 0444, false);
}