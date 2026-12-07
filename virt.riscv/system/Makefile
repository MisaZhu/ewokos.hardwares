include make.inc

export HW=virt
export ARCH=riscv
#export ARCH_VER=v7

ifeq ($(FS),)
FS=ext3
endif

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

export BSP_LFLAGS= -lbsp -larch_virt

all: x_sys
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc

DIRS = libs $(SYS_ROOT_DIR)/basic $(SYS_ROOT_DIR)/gui drivers $(SYS_ROOT_DIR)/network $(SYS_ROOT_DIR)/xwin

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
drivers: $(SYS_ROOT_DIR)/gui
	@$(MAKE) -C drivers
# xwin's xcores links libsocket.a, which the shared network phase builds
$(SYS_ROOT_DIR)/network: $(SYS_ROOT_DIR)/gui
	@$(MAKE) -C $(SYS_ROOT_DIR)/network
$(SYS_ROOT_DIR)/xwin: $(SYS_ROOT_DIR)/network
	@$(MAKE) -C $(SYS_ROOT_DIR)/xwin

x_sys: $(DIRS)
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/. ${TARGET_DIR}/etc/
	@$(MAKE) final

HW_KERNEL_DIR = ../kernel

kernel:
	$(MAKE) -C $(HW_KERNEL_DIR)

kclean:
	$(MAKE) -C $(HW_KERNEL_DIR) clean

# raw ext2/ext3 rootfs image (no partition table: the kernel's
# get_rootfs_entry falls back to sector 0), same layout as porting.qemu's
# sd target. QEMU loads it at 0xe0000000 (kernel/config.mk); 512MB matches
# the initrd window mapped in kernel bsp/hw_info_arch.c.
SD = root_$(ARCH).img
sd:
	@echo "\n====building ${FS} format sdcard image===="
#512M ext2/ext3 sd
	rm -fr ${SD}
	dd if=/dev/zero of=${SD} bs=1k count=512k
#make ext2/ext3 fs with: block_size=4096 inode_size=128
	mke2fs -t ${FS} -b 4096 -I 128 ${SD}

	cd $(FINAL_DIR); \
	find . -type f | e2cp -ap -G0 -O0 -d ../${SD}:/

	@echo "==== ${FS} format sdcard image created  ====\n"

# package on demand when run is asked for without a prior make sd
$(SD):
	$(MAKE) sd

run: kernel $(SD)
	$(MAKE) -C $(HW_KERNEL_DIR) run

.PHONY: x_sys prep libs drivers $(DIRS) kernel kclean sd run

CLEAN_DIRS = libs drivers $(SYS_ROOT_DIR)/xwin $(SYS_ROOT_DIR)/gui $(SYS_ROOT_DIR)/network $(SYS_ROOT_DIR)/basic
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
