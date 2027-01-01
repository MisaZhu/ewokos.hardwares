# Apple M4 MacBook Pro (14-inch, Mac16,1 / J604AP / T8132) SKU build entry.
#
# apple/m4 is a SoC family: system/ holds the shared module pool (no
# Makefile of its own), skus/macbookpro/ holds this build entry plus every
# file that differs from the Mac mini SKU (displayd ATC/DCP tuning, SMC
# powerd, mtphid/kbdlightd, sdhci bsp, ...).  Shared module Makefiles
# resolve sources SKU-first through ../sku.mk; objects land in
# build/obj/$(ARCH) so the two SKUs never share a .o.
#
#   make basic        minimal bootstrap rootfs (build_aarch64/)
#   make desktop      full desktop
#   make kernel       kernel image (shared apple/m4/kernel, SKU=macbookpro)
#   make efi          BOOTAA64.EFI + KERNEL.BIN + INITRAMFS.IMG bundle
include make.inc

ifeq ($(MAKELEVEL),0)
ifeq ($(filter -j%,$(MAKEFLAGS)),)
NPROCS := $(shell sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)
MAKEFLAGS += -j$(NPROCS)
endif
endif

EWOKOS_ROOT_DIR = $(ewokos)
BUILD_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

all: desktop
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc

# Minimal bootstrap image for the M4 MacBook Pro kernel bringup: shared
# system/basic (core/vfsd/init/shell + ramfs+timer daemons) plus this
# machine's libbsp.
basic: basic_sys
	@$(MAKE) final

desktop: desktop_sys
	@$(MAKE) final
	@chmod 1777 $(FINAL_DIR)/tmp

kernel:
	$(MAKE) -C $(M4_DIR)/kernel SKU=$(SKU)

efi:
	$(MAKE) -C $(M4_DIR)/efi SKU=$(SKU)

platform_headers:
	@mkdir -p $(BUILD_DIR)/include
	@cp -p $(SKU_INC_DIR)/apple_m4_platform.h $(BUILD_DIR)/include/

basic_sys: kernel_heads ewok_heads platform_headers
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)
	$(MAKE) -C $(M4_SYSTEM)/libs/agx
	$(MAKE) -C $(M4_SYSTEM)/libs/bsp
	$(MAKE) -C $(SKU_SYSTEM)/libs/kuda
	$(MAKE) -C $(SYS_ROOT_DIR)/basic
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/displaymand
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/g2dd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/usbhostd BSP_LFLAGS=-lbsp
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/usbfat32fsd BSP_LFLAGS=-lbsp
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_keybd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_moused
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_touchpadd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/btd BSP_LFLAGS=-lbsp
	$(MAKE) -C $(M4_SYSTEM)/drivers/ttyd
	$(MAKE) -C $(M4_SYSTEM)/drivers/net
	$(MAKE) -C $(M4_SYSTEM)/drivers/powerd
	$(MAKE) -C $(M4_SYSTEM)/drivers/displayd
	$(MAKE) -C $(M4_SYSTEM)/drivers/wlan
	$(MAKE) -C $(M4_SYSTEM)/drivers/m4soundd
	$(MAKE) -C $(M4_SYSTEM)/drivers/m4avdd
	$(MAKE) -C $(M4_DIR)/bin/dvfsprobe
	$(MAKE) -C $(SKU_SYSTEM)/drivers/mtphid
	$(MAKE) -C $(SKU_SYSTEM)/drivers/kbdlightd
	$(MAKE) -C $(SYS_ROOT_DIR)/network HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/vncd
	@if [ ! -d $(FIRMWARE_DIR)/brcm ] || [ ! -f $(FIRMWARE_DIR)/apple/avd-fw-v5-t1.bin ] || [ ! -f $(FIRMWARE_DIR)/apple/tpmtfw-j604.bin ]; then \
		echo "ERROR: missing Apple M4 firmware; obtain it per docs/firmware.md (MacBook Pro firmware must be captured from this target)"; exit 1; \
	fi
	@mkdir -p $(TARGET_DIR)/etc/firmware/brcm $(TARGET_DIR)/usr/lib/firmware/apple
	@cp -p $(FIRMWARE_DIR)/brcm/* $(TARGET_DIR)/etc/firmware/brcm/
	@cp -p $(FIRMWARE_DIR)/apple/avd-fw-v5-t1.bin $(FIRMWARE_DIR)/apple/tpmtfw-j604.bin $(TARGET_DIR)/usr/lib/firmware/apple/
	@mkdir -p $(TARGET_DIR)/etc/kernel
	@cp -p etc/init.ramfs.rd $(TARGET_DIR)/etc/
	@cp -p etc/kernel/kernel.conf $(TARGET_DIR)/etc/kernel/

desktop_sys: basic_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/fontd
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/libs
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/drivers
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/bin
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/apps
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/sbin
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/xwm/misa
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/xwm/opencde
	@cp -p $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)/rootfs/apps/sysmonitor/sysmonitor \
		$(TARGET_DIR)/bin/x/sysmonitor
	@mkdir -p $(TARGET_DIR)/usr/system/fonts $(TARGET_DIR)/usr/system/icons \
		$(TARGET_DIR)/usr/system/images $(TARGET_DIR)/usr/x/themes \
		$(TARGET_DIR)/usr/x/xlauncher $(TARGET_DIR)/usr/x/xwm/misa \
		$(TARGET_DIR)/usr/x/xwm/opencde \
		$(TARGET_DIR)/etc/x $(TARGET_DIR)/home/misa $(TARGET_DIR)/tmp
	@chmod 1777 $(TARGET_DIR)/tmp
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/system/images/. $(TARGET_DIR)/usr/system/images/
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/system/icons/. $(TARGET_DIR)/usr/system/icons/
	@cp -Rp $(SYS_ROOT_DIR)/gui/usr/system/icons/. $(TARGET_DIR)/usr/system/icons/
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/fonts/*.ttf $(TARGET_DIR)/usr/system/fonts/
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/fonts.json $(TARGET_DIR)/usr/system/fonts.json
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/images/logos/* \
		$(TARGET_DIR)/usr/system/images/logos/
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/x/themes/. $(TARGET_DIR)/usr/x/themes/
	@mkdir -p $(TARGET_DIR)/usr/x/themes/misa/xfinder \
		$(TARGET_DIR)/usr/x/themes/misa/xapps \
		$(TARGET_DIR)/usr/x/themes/misa/xterm \
		$(TARGET_DIR)/usr/x/themes/misa/xcores \
		$(TARGET_DIR)/usr/x/themes/misa/setup
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xfinder/res/icon.png \
		$(TARGET_DIR)/usr/x/themes/misa/xfinder/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xapps/res/icon.png \
		$(TARGET_DIR)/usr/x/themes/misa/xapps/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xterm/res/icon.png \
		$(TARGET_DIR)/usr/x/themes/misa/xterm/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/utils/xcores/res/icon.png \
		$(TARGET_DIR)/usr/x/themes/misa/xcores/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/setup/res/icon.png \
		$(TARGET_DIR)/usr/x/themes/misa/setup/icon.png
	@cp -p $(EWOKOS_ROOT_DIR)/projects/usr/x/xlauncher/xlauncher.json \
		$(TARGET_DIR)/usr/x/xlauncher/xlauncher.json
	@cp -p $(SYS_ROOT_DIR)/xwin/etc/x/x.json $(TARGET_DIR)/etc/x/x.json
	@cp -p $(SYS_ROOT_DIR)/xwin/etc/x/xtouchpad.json $(TARGET_DIR)/etc/x/xtouchpad.json
	@cp -p etc/init.rd etc/display.json $(TARGET_DIR)/etc/
	@cp -Rp etc/x/. $(TARGET_DIR)/etc/x/

clean:
	@for dir in libs/agx libs/bsp drivers/ttyd drivers/net drivers/powerd \
		drivers/displayd drivers/wlan drivers/m4soundd drivers/m4avdd; do \
		$(MAKE) -C $(M4_SYSTEM)/$$dir clean; \
	done
	$(MAKE) -C $(SKU_SYSTEM)/libs/kuda clean
	$(MAKE) -C $(M4_SYSTEM)/libs/m4pglc clean
	$(MAKE) -C $(SKU_SYSTEM)/drivers/mtphid clean
	$(MAKE) -C $(SKU_SYSTEM)/drivers/kbdlightd clean
	$(MAKE) -C $(SYS_ROOT_DIR)/basic clean
	$(MAKE) -C $(M4_DIR)/kernel SKU=$(SKU) clean
	$(MAKE) -C $(M4_DIR)/efi SKU=$(SKU) clean
	rm -rf $(BUILD_DIR)
	rm -rf build_$(ARCH)
	rm -rf $(SKU_BUILD)

.PHONY: all basic basic_sys desktop desktop_sys kernel efi platform_headers clean