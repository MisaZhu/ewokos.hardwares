# MTT E300 boot bundle: kernel ARM64 Image + ext3 initramfs.
#
# Build kernel/ and system/ first.  This Makefile validates those outputs
# and packs them for U-Boot TFTP (`booti ${kerneladdr} ${initrdaddr}:size
# ${dtbaddr}`); it does not invoke the source builds.
#
# KERNEL_VARIANT= selects the kernel build: empty (default, SMP 12-core) or
# _up (single-core).  The packed image is always named kernel.bin.

KERNEL_VARIANT ?=
KERNEL_INPUT = ../kernel/kernel$(KERNEL_VARIANT).bin
SYSTEM_ROOT = ../system/build_aarch64
FW_FILE = ../system/firmware/mthreads/mtfw-gen2_1.bin

KERNEL_IMAGE = kernel.bin
INITRAMFS_IMAGE = initramfs.img
RAMFS_STAGING = build/initramfs
INITRAMFS_MB ?= 80

SYSTEM_FILES = \
	$(SYSTEM_ROOT)/etc/kernel/kernel.conf \
	$(SYSTEM_ROOT)/etc/passwd $(SYSTEM_ROOT)/etc/group \
	$(SYSTEM_ROOT)/etc/init.ramfs.rd \
	$(SYSTEM_ROOT)/sbin/init $(SYSTEM_ROOT)/sbin/core \
	$(SYSTEM_ROOT)/sbin/vfsd $(SYSTEM_ROOT)/sbin/sdfsd \
	$(SYSTEM_ROOT)/sbin/switchroot $(SYSTEM_ROOT)/sbin/sessiond \
	$(SYSTEM_ROOT)/bin/ipcserv $(SYSTEM_ROOT)/bin/shell \
	$(SYSTEM_ROOT)/bin/login $(SYSTEM_ROOT)/bin/session \
	$(SYSTEM_ROOT)/bin/bgrun \
	$(SYSTEM_ROOT)/bin/ls $(SYSTEM_ROOT)/bin/cat \
	$(SYSTEM_ROOT)/bin/echo $(SYSTEM_ROOT)/bin/ps \
	$(SYSTEM_ROOT)/bin/uname $(SYSTEM_ROOT)/bin/sysinfo \
	$(SYSTEM_ROOT)/bin/df $(SYSTEM_ROOT)/bin/mount \
	$(SYSTEM_ROOT)/bin/sleep $(SYSTEM_ROOT)/bin/hwprobe \
	$(SYSTEM_ROOT)/bin/nettest \
	$(SYSTEM_ROOT)/bin/devcmd \
	$(SYSTEM_ROOT)/drivers/e300/uartd \
	$(SYSTEM_ROOT)/drivers/e300/net \
	$(SYSTEM_ROOT)/drivers/e300/usbhostd \
	$(SYSTEM_ROOT)/drivers/e300/hid_keybd \
	$(SYSTEM_ROOT)/drivers/e300/hid_moused \
	$(SYSTEM_ROOT)/drivers/e300/fbdisplayd \
	$(SYSTEM_ROOT)/drivers/e300/g2dd \
	$(SYSTEM_ROOT)/drivers/xserverd \
	$(SYSTEM_ROOT)/sbin/x/xmouse \
	$(SYSTEM_ROOT)/sbin/x/xim_none \
	$(SYSTEM_ROOT)/sbin/x/xwm/misa \
	$(SYSTEM_ROOT)/bin/x/xsession \
	$(SYSTEM_ROOT)/bin/x/statusbar \
	$(SYSTEM_ROOT)/bin/x/xlauncher \
	$(SYSTEM_ROOT)/apps/xfinder/xfinder \
	$(SYSTEM_ROOT)/etc/x/x.json \
	$(SYSTEM_ROOT)/etc/x/xinit.rd \
	$(SYSTEM_ROOT)/usr/x/xwm/misa/theme.json \
	$(SYSTEM_ROOT)/drivers/displaymand \
	$(SYSTEM_ROOT)/drivers/fontd \
	$(SYSTEM_ROOT)/drivers/consoled \
	$(SYSTEM_ROOT)/bin/load_font \
	$(SYSTEM_ROOT)/etc/init.rd \
	$(SYSTEM_ROOT)/etc/console.json \
	$(SYSTEM_ROOT)/usr/system/fonts.json \
	$(SYSTEM_ROOT)/usr/system/fonts/system.ttf \
	$(SYSTEM_ROOT)/usr/system/icons/cpu.png \
	$(SYSTEM_ROOT)/drivers/netd \
	$(SYSTEM_ROOT)/drivers/fand \
	$(SYSTEM_ROOT)/drivers/timerd $(SYSTEM_ROOT)/drivers/piped \
	$(SYSTEM_ROOT)/drivers/ramfsd $(SYSTEM_ROOT)/drivers/nulld \
	$(SYSTEM_ROOT)/drivers/logd \
	$(FW_FILE)

.PHONY: all kernel initramfs clean FORCE

all: $(KERNEL_IMAGE) $(INITRAMFS_IMAGE)

kernel: $(KERNEL_IMAGE)
initramfs: $(INITRAMFS_IMAGE)

$(KERNEL_IMAGE): FORCE
	@if [ ! -f "$(KERNEL_INPUT)" ]; then \
		echo "ERROR: missing $(KERNEL_INPUT)"; \
		echo "       build the kernel first: make -C hardwares/mthreads/mtt.e300/kernel [SMP=yes]"; \
		exit 1; \
	fi
	cp -p "$(KERNEL_INPUT)" "$@"

$(INITRAMFS_IMAGE): FORCE
	@missing=0; for f in $(SYSTEM_FILES); do \
		if [ ! -f "$$f" ]; then echo "ERROR: missing system output $$f"; missing=1; fi; \
	done; if [ $$missing -ne 0 ]; then \
		echo "       build the system first: make -C hardwares/mthreads/mtt.e300/system"; \
		exit 1; \
	fi
	@rm -rf "$(RAMFS_STAGING)"
	@mkdir -p "$(RAMFS_STAGING)/etc/kernel" "$(RAMFS_STAGING)/sbin" \
		"$(RAMFS_STAGING)/bin" "$(RAMFS_STAGING)/drivers" \
		"$(RAMFS_STAGING)/apps" "$(RAMFS_STAGING)/usr" \
		"$(RAMFS_STAGING)/etc/firmware/mthreads" \
		"$(RAMFS_STAGING)/home/root" "$(RAMFS_STAGING)/home/misa"
	@: > "$(RAMFS_STAGING)/home/root/pgl_direct"
	@cp -Rp "$(SYSTEM_ROOT)/sbin/." "$(RAMFS_STAGING)/sbin/"
	@cp -Rp "$(SYSTEM_ROOT)/bin/." "$(RAMFS_STAGING)/bin/"
	@cp -Rp "$(SYSTEM_ROOT)/drivers/." "$(RAMFS_STAGING)/drivers/"
	@cp -Rp "$(SYSTEM_ROOT)/apps/." "$(RAMFS_STAGING)/apps/"
	@cp -Rp "$(SYSTEM_ROOT)/usr/." "$(RAMFS_STAGING)/usr/"
	@cp -Rp "$(SYSTEM_ROOT)/etc/." "$(RAMFS_STAGING)/etc/"
	@if [ -d "$(SYSTEM_ROOT)/lib" ]; then mkdir -p "$(RAMFS_STAGING)/lib"; \
		cp -Rp "$(SYSTEM_ROOT)/lib/." "$(RAMFS_STAGING)/lib/"; fi
	@cp -Rp ../system/firmware/mthreads/. "$(RAMFS_STAGING)/etc/firmware/mthreads/"
	@dd if=/dev/zero of="$@" bs=1k count=$$(expr $(INITRAMFS_MB) \* 1024)
	@mke2fs -t ext3 -b 4096 -I 128 -J size=4 "$@"
	@cd "$(RAMFS_STAGING)" && find . -type f | e2cp -ap -G0 -O0 -d "$(abspath $@):/"
	@echo "==== $@ created from prebuilt kernel/system outputs ===="


clean:
	rm -f $(KERNEL_IMAGE) $(INITRAMFS_IMAGE)
	rm -rf build/initramfs

FORCE:
