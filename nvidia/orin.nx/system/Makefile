include make.inc

# default to parallel build; sub-makes share the jobserver via $(MAKE)
ifeq ($(MAKELEVEL),0)
ifeq ($(filter -j%,$(MAKEFLAGS)),)
NPROCS := $(shell sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)
MAKEFLAGS += -j$(NPROCS)
endif
endif

EWOKOS_ROOT_DIR = $(ewokos)
INST_DIR = /usr/local/ewokos
BUILD_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

# GA10B GPU firmware blobs (NVIDIA proprietary, extracted from the L4T
# nvidia-l4t-firmware deb).  Kept OUTSIDE the repo, same path ../efi packs into
# the boot RAMFS; the persistent rootfs needs it too for ga10b_probe().
GPU_FW_DIR ?= /Users/tony/work/gpu-fw/ga10b

# Orin NX runs the orin.nano user space (HW=orin.nano, /drivers/orin.nano/):
# libbsp and fbdisplayd are this machine's own (HDMI scan-out handed over by
# UEFI); the GA10B/kuda libraries, the other drivers, etc/ and the VIC
# firmware are built and copied from orin.nano.  Both machines stage into the
# same SDK dir (system/build_aarch64/orin.nano): clean it when switching.
NANO_SYSTEM = $(abspath ../../orin.nano/system)

# Persistent rootfs policy staged into etc/kernel/kernel.conf.  auto tries
# the boot medium's backend first (SD slot or USB) and then the other
# external rootfs backends, so the same card boots from either the onboard
# SD slot or a USB reader.  Override with ROOTFS_POLICY=usb|sd|nvme.
# Self-root packing (../efi SELF_ROOT=1) still rewrites the packed copy to
# rootfs=self.
ROOTFS_POLICY ?= auto

# Bring-up port: console-only basic system (serial shell on the boot RAMFS)
# plus the shared USB host stack (xHCI + usbhostd + HID + MSC FAT32).
all: basic usb
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc

# Strict order: basic_sys -> usb -> final.  `final` copies the build rootfs
# into the tree the efi packer reads; running it in parallel with the usb
# installs once captured a mid-relink (0-byte) usbhostd.
basic: usb
	@$(MAKE) final

# Platform headers consumed by user-space: the shared boot hand-off layout
# (qcom8gen3_platform.h, reused verbatim).  init's per-machine boot answers
# come from libbsp's bsp_init contract, not from machine_conf.h (which stays
# kernel-only).
platform_headers:
	@mkdir -p $(BUILD_DIR)/include
	@cp -p ../include/qcom8gen3_platform.h $(BUILD_DIR)/include/
	@cp -p ../include/orin_net.h $(BUILD_DIR)/include/

basic_sys: kernel_heads ewok_heads platform_headers
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)
	$(MAKE) -C libs
	$(MAKE) -C $(SYS_ROOT_DIR)/basic
	$(MAKE) -C drivers basic
	# netd/nfsfsd include the socket API headers installed by this library.
	$(MAKE) -C $(SYS_ROOT_DIR)/network/libs/socket
	# netd: shared TCP/IP stack (DHCP) on top of the machine /dev/eth0.
	$(MAKE) -C $(SYS_ROOT_DIR)/network/drivers/netd
	$(MAKE) -C $(SYS_ROOT_DIR)/network/drivers/nfsfsd
	# VIC falcon ucode (linux-firmware nvidia/tegra234/vic.bin, redistributable
	# per LICENCE.nvidia) for the vicprobe M1 bring-up.
	@mkdir -p $(TARGET_DIR)/drivers/$(HW)/firmware
	@cp -p $(NANO_SYSTEM)/firmware/vic.bin $(NANO_SYSTEM)/firmware/LICENCE.nvidia $(TARGET_DIR)/drivers/$(HW)/firmware/
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp $(NANO_SYSTEM)/etc/basic/. ${TARGET_DIR}/etc/
	@sed -i.bak -E 's/^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*[A-Za-z]+.*/rootfs = $(ROOTFS_POLICY)/' \
		$(TARGET_DIR)/etc/kernel/kernel.conf
	@rm -f $(TARGET_DIR)/etc/kernel/kernel.conf.bak
	@grep -q '^rootfs = $(ROOTFS_POLICY)' $(TARGET_DIR)/etc/kernel/kernel.conf || { \
		echo "ERROR: failed to set rootfs=$(ROOTFS_POLICY) in kernel.conf"; exit 1; }
	# ops.cubin next to the models: llm needs it, and the boot image's
	# /boot/fs/kuda copy is not reachable from the persistent root.
	@mkdir -p $(TARGET_DIR)/models
	@cp -p $(ewokos)/projects/kuda/cubin/ops.cubin $(TARGET_DIR)/models/
	# GA10B firmware at the libga10b default path: ga10b_probe() gates the GPU
	# backend on /fs/nvidia/ga10b, so without it every KUDA app silently falls
	# back to the CPU simulation backend.
	@if [ -d "$(GPU_FW_DIR)" ]; then \
		mkdir -p $(TARGET_DIR)/fs/nvidia/ga10b; \
		cp -p "$(GPU_FW_DIR)"/*.bin "$(GPU_FW_DIR)"/*.prod \
			$(TARGET_DIR)/fs/nvidia/ga10b/; \
	fi

# Shared USB host stack on the machine bsp_usb contract: usbhostd does
# enumeration/hub/HID fan-out, hid_keybd/hid_moused consume reports,
# usbfat32fsd mounts a claimed MSC stick at /mnt/udisk0.
USB_DRIVERS = usbhostd hid_keybd hid_moused usbfat32fsd mtpfsd
usb: basic_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs/usb
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs/hid
	for d in $(USB_DRIVERS); do $(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/$$d || exit 1; done

# Minimal framebuffer GUI on the working linear scan-out FB: the shared
# display server (displayd) driven by the machine fbdisplayd, plus the
# display manager, font and console daemons and a graphical console
# session.  g2dd is the shared 2D offload daemon: its Orin back end is
# software (NEON) by default and only touches the VIC engine when
# /tmp/vic2d.cfg opts in (VIC2D_ENABLE=1) after staged vicprobe bring-up.
# USB HID input comes from the usb target.
# `make gui` stages the full rootfs; ../efi packs the GUI profile + assets.
GUI_DRIVERS = displaymand consoled fontd g2dd
gui: gui_sys
	@$(MAKE) final

gui_sys: usb
	$(MAKE) -C $(SYS_ROOT_DIR)/gui mkdirs
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/bin
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/sbin
	for d in $(GUI_DRIVERS); do $(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/$$d || exit 1; done
	$(MAKE) -C drivers gui
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp $(NANO_SYSTEM)/etc/gui/. ${TARGET_DIR}/etc/

# Full xwin desktop on the framebuffer: the shared X server (xserverd
# /dev/x), the misawm window manager session, statusbar/xlauncher, and
# USB keyboard/mouse input (xim_none/xmouse).  Rendering rides g2dd (NEON
# software by default; gated VIC 2D offload, see the gui target).  No
# touch, wlan, btd or audio on Orin.
# `make x` stages the full rootfs; ../efi packs the X profile + assets.
x: x_sys
	@$(MAKE) final

x_sys: gui_sys
	# libsocket: the shared socket API over netd (Orin runs netd/DHCP on
	# /dev/eth0).  Only the xwin xcores/xprocs apps link it; build just this
	# lib, not the full network stack (wolfssl/sshd/etc. are not needed).
	$(MAKE) -C $(SYS_ROOT_DIR)/network/libs/socket
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp $(NANO_SYSTEM)/etc/xwin/. ${TARGET_DIR}/etc/

CLEAN_DIRS = libs drivers $(SYS_ROOT_DIR)/basic $(SYS_ROOT_DIR)/gui $(SYS_ROOT_DIR)/xwin
clean:
ifneq ($(CLEAN_PROJS_ONLY),)
	@$(MAKE) projs_clean PROJ_CLEAN_DIRS="$(PROJ_GOALS)"
else
	@for dir in $(CLEAN_DIRS); do \
		$(MAKE) -C $$dir clean; \
	done
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects HW=$(HW) clean
	rm -fr $(BUILD_DIR)
	rm -fr $(FINAL_DIR)
endif

ifeq ($(FS),)
FS=ext3
endif
# Complete persistent rootfs image (USB rootfs: write it to the stick's ext3
# partition).  The staged tree is the one ../efi SELF_ROOT=0 packs against;
# 512MB holds a full X desktop rootfs (basic + usb + gui + xwin + assets).
ifeq ($(ROOTFS_MB),)
ROOTFS_MB=512
endif

SD = ../root_$(ARCH).img
sd:
	@if [ -z "$$(ls -A $(FINAL_DIR) 2>/dev/null)" ]; then \
		echo "ERROR: $(FINAL_DIR) is empty -- run 'make basic' (or gui/x) first"; \
		exit 1; \
	fi
	@echo "\n==== building ${FS} rootfs image ($(ROOTFS_MB) MB) ===="
	dd if=/dev/zero of=${SD} bs=1k count=$(shell expr $(ROOTFS_MB) \* 1024)
	mke2fs -t ${FS} -b 4096 -I 128 ${SD}
	@for d in boot dev tmp mnt proc sys home home/root home/misa; do \
		mode=0755; \
		case $$d in tmp|mnt) mode=0777;; esac; \
		e2mkdir -G 0 -O 0 -P $$mode ${SD}:/$$d; \
	done
	cd $(FINAL_DIR); \
	find . -type f | e2cp -ap -G0 -O0 -d ../${SD}:/
	@echo "==== ${FS} rootfs image created (${SD}) ===="

.PHONY: all basic basic_sys usb gui gui_sys x x_sys platform_headers clean sd
