include make.inc

# default to parallel build; sub-makes share the jobserver via $(MAKE)
ifeq ($(MAKELEVEL),0)
ifeq ($(filter -j%,$(MAKEFLAGS)),)
NPROCS := $(shell sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)
MAKEFLAGS += -j$(NPROCS)
endif
endif

EWOKOS_ROOT_DIR = $(ewokos)
BUILD_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

# Console-only bring-up image: shared system/basic (core/vfsd/init/shell +
# ramfs+timer daemons) plus this machine's libbsp and the 16550 uartd.
all: basic
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc

basic: basic_sys
	@$(MAKE) final

platform_headers:
	@mkdir -p $(BUILD_DIR)/include
	@cp -p ../include/mtt_e300_platform.h $(BUILD_DIR)/include/

basic_sys: kernel_heads ewok_heads platform_headers
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)
	$(MAKE) -C libs
	$(MAKE) -C $(SYS_ROOT_DIR)/basic
	$(MAKE) -C bin
	$(MAKE) -C drivers
	$(MAKE) -C $(SYS_ROOT_DIR)/network/libs/socket
	$(MAKE) -C $(SYS_ROOT_DIR)/network/drivers/netd
	$(MAKE) -C bin nettest
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs/usb
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs/hid
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/usbhostd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_keybd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_moused
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/basic/. ${TARGET_DIR}/etc/

clean:
	@for dir in libs drivers; do $(MAKE) -C $$dir clean; done
	$(MAKE) -C $(SYS_ROOT_DIR)/basic clean
	rm -rf $(BUILD_DIR)
	rm -rf build_$(ARCH)

.PHONY: all basic basic_sys platform_headers clean
