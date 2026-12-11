include make.inc

export HW=k3
export ARCH=riscv

EWOKOS_ROOT_DIR = ../../..

# default to parallel build; sub-makes share the jobserver via $(MAKE)
ifeq ($(MAKELEVEL),0)
ifeq ($(filter -j%,$(MAKEFLAGS)),)
NPROCS := $(shell sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)
MAKEFLAGS += -j$(NPROCS)
endif
endif
SYS_ROOT_DIR = ${EWOKOS_ROOT_DIR}/system
INST_DIR = /usr/local/ewokos
BUILD_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

export BSP_LFLAGS= -lbsp -larch_k3

all: x_sys
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc
FINAL_DIR = build_$(ARCH)/$(HW)-rootfs

DIRS = libs $(SYS_ROOT_DIR)/basic $(SYS_ROOT_DIR)/gui drivers bin $(SYS_ROOT_DIR)/xwin

# parallel phases with the same ordering the old serial loop guaranteed
prep:
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)

libs: prep kernel_heads ewok_heads
	@$(MAKE) -C libs
$(SYS_ROOT_DIR)/basic: libs
	@$(MAKE) -C $(SYS_ROOT_DIR)/basic
$(SYS_ROOT_DIR)/gui: $(SYS_ROOT_DIR)/basic
	@$(MAKE) -C $(SYS_ROOT_DIR)/gui
drivers: $(SYS_ROOT_DIR)/basic
	@$(MAKE) -C drivers
bin: drivers
	@$(MAKE) -C bin
$(SYS_ROOT_DIR)/xwin: $(SYS_ROOT_DIR)/gui
	@$(MAKE) -C $(SYS_ROOT_DIR)/xwin

K3_APPS = ipcserv bgrun session login shell echo cat ls ps sleep pwd uname whoami

basic: $(SYS_ROOT_DIR)/basic

k3_apps: $(SYS_ROOT_DIR)/basic
	@for app in $(K3_APPS); do \
		$(MAKE) -C $(SYS_ROOT_DIR)/basic/bin/$$app || exit 1; \
	done

rootfs: basic drivers bin k3_apps
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/. ${TARGET_DIR}/etc/
	@$(MAKE) final

x_sys: $(DIRS)
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/. ${TARGET_DIR}/etc/
	@$(MAKE) final

.PHONY: x_sys rootfs basic k3_apps prep libs drivers bin $(DIRS)

CLEAN_DIRS = libs drivers bin $(SYS_ROOT_DIR)/xwin $(SYS_ROOT_DIR)/gui $(SYS_ROOT_DIR)/basic
clean:
	@for dir in $(CLEAN_DIRS); do \
		$(MAKE) -C $$dir clean; \
	done
	rm -fr $(BUILD_DIR)
	rm -fr $(FINAL_DIR)
