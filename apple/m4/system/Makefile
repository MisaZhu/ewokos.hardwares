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

# Minimal bootstrap image for the M4 kernel bringup: shared system/basic
# (core/vfsd/init/shell + ramfs+timer daemons) plus this machine's libbsp.
basic: basic_sys
	@$(MAKE) final

desktop: desktop_sys
	@$(MAKE) 3d_apps
	@$(MAKE) ai_stack
	@$(MAKE) final
	@chmod 1777 $(FINAL_DIR)/tmp

platform_headers:
	@mkdir -p $(BUILD_DIR)/include
	@cp -p ../include/apple_m4_platform.h $(BUILD_DIR)/include/

basic_sys: kernel_heads ewok_heads platform_headers
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)
	$(MAKE) -C libs
	$(MAKE) -C $(SYS_ROOT_DIR)/basic
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/libs
# kuda_vec_add/kuda_graph link libg2dclient (gui/libs phase) plus the
# basic-phase libc archives, so they can only link after both phases.
	$(MAKE) -C libs/kuda test
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/displaymand
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/g2dd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/usbhostd BSP_LFLAGS=-lbsp
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/usbfat32fsd BSP_LFLAGS=-lbsp
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_keybd
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/hid_moused
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/btd BSP_LFLAGS=-lbsp
	$(MAKE) -C drivers
	$(MAKE) -C $(SYS_ROOT_DIR)/network HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/vncd
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/kllm HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/llm HW=$(HW) ARCH=$(ARCH)
# llm's default --cubin is ops.cubin: stage the shared m4 image under that
# name (the m4 backend sniffs the m4k magic, extension-independent; same
# idiom as dgx.spark's ops.dgx.cubin -> /models/ops.cubin).
	@mkdir -p $(TARGET_DIR)/models
	@cp -p $(TARGET_DIR)/lib/kuda/ops.m4 $(TARGET_DIR)/models/ops.cubin
	@if [ ! -d ../firmware/brcm ] || [ ! -f ../firmware/apple/avd-fw-v5-t1.bin ]; then \
		echo "ERROR: missing Apple M4 firmware; obtain it per docs/firmware.md"; exit 1; \
	fi
	@mkdir -p ${TARGET_DIR}/etc/firmware/brcm ${TARGET_DIR}/usr/lib/firmware/apple
	@cp -p ../firmware/brcm/* ${TARGET_DIR}/etc/firmware/brcm/
	@cp -p ../firmware/apple/avd-fw-v5-t1.bin ${TARGET_DIR}/usr/lib/firmware/apple/
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/basic/. ${TARGET_DIR}/etc/

desktop_sys: basic_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/gui/drivers/fontd
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/libs
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/drivers
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/bin
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/apps
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/sbin
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin/xwm/misa
	@cp -p $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)/rootfs/apps/sysmonitor/sysmonitor \
		${TARGET_DIR}/bin/x/sysmonitor
	@mkdir -p ${TARGET_DIR}/usr/system/fonts ${TARGET_DIR}/usr/system/icons \
		${TARGET_DIR}/usr/system/images ${TARGET_DIR}/usr/x/themes \
		${TARGET_DIR}/usr/x/xlauncher ${TARGET_DIR}/usr/x/xwm/misa \
		${TARGET_DIR}/etc/x ${TARGET_DIR}/etc/network \
		${TARGET_DIR}/home/misa ${TARGET_DIR}/tmp
	@chmod 1777 ${TARGET_DIR}/tmp
	@chmod 0777 ${TARGET_DIR}/etc/network
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/system/images/. ${TARGET_DIR}/usr/system/images/
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/system/icons/. ${TARGET_DIR}/usr/system/icons/
	@cp -Rp $(SYS_ROOT_DIR)/gui/usr/system/icons/. ${TARGET_DIR}/usr/system/icons/
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/fonts/*.ttf ${TARGET_DIR}/usr/system/fonts/
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/fonts.json ${TARGET_DIR}/usr/system/fonts.json
	@cp -p $(SYS_ROOT_DIR)/gui/usr/system/images/logos/* \
		${TARGET_DIR}/usr/system/images/logos/
	@cp -Rp $(SYS_ROOT_DIR)/xwin/usr/x/themes/. ${TARGET_DIR}/usr/x/themes/
	@mkdir -p ${TARGET_DIR}/usr/x/themes/misa/xfinder \
		${TARGET_DIR}/usr/x/themes/misa/xapps \
		${TARGET_DIR}/usr/x/themes/misa/xterm \
		${TARGET_DIR}/usr/x/themes/misa/xcores \
		${TARGET_DIR}/usr/x/themes/misa/setup
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xfinder/res/icon.png \
		${TARGET_DIR}/usr/x/themes/misa/xfinder/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xapps/res/icon.png \
		${TARGET_DIR}/usr/x/themes/misa/xapps/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/xterm/res/icon.png \
		${TARGET_DIR}/usr/x/themes/misa/xterm/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/utils/xcores/res/icon.png \
		${TARGET_DIR}/usr/x/themes/misa/xcores/icon.png
	@cp -p $(SYS_ROOT_DIR)/xwin/apps/setup/res/icon.png \
		${TARGET_DIR}/usr/x/themes/misa/setup/icon.png
	@cp -p $(EWOKOS_ROOT_DIR)/projects/usr/x/xlauncher/xlauncher.json \
		${TARGET_DIR}/usr/x/xlauncher/xlauncher.json
	@cp -p $(SYS_ROOT_DIR)/xwin/etc/x/x.json ${TARGET_DIR}/etc/x/x.json
	@cp -Rp etc/xwin/. ${TARGET_DIR}/etc/

3d_apps:
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects HW=$(HW) ARCH=$(ARCH) opengl vulkan imgui
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/3dapps/opengl/ocean HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/3dapps/opengl/teapot HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/3dapps/vulkan/vktuner HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/3dapps/vulkan/vkteapot HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/3dapps/vulkan/vkmatrix HW=$(HW) ARCH=$(ARCH)
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects/vulkan/bin HW=$(HW) ARCH=$(ARCH)

# CPython 3.12 + torch/vllm/sglang subsets.  _torch binds the staged
# libkudabsp.a via the capability probe in projects/Python/3.12/Makefile
# (no board-name gate), so GPU dispatch rides the same shared ops.m4
# image (/lib/kuda/ops.m4, torch's kuda_dev.c fallback).  One make
# invocation: projects/Makefile's ordering edges serialize
# Python -> PyTorch -> vLLM -> SGLang under -j.
ai_stack: basic_sys
	$(MAKE) -C $(EWOKOS_ROOT_DIR)/projects HW=$(HW) ARCH=$(ARCH) Python PyTorch vLLM SGLang

clean:
	@for dir in libs bin drivers; do $(MAKE) -C $$dir clean; done
	$(MAKE) -C $(SYS_ROOT_DIR)/basic clean
	rm -rf $(BUILD_DIR)
	rm -rf build_$(ARCH)

.PHONY: all basic basic_sys desktop desktop_sys 3d_apps ai_stack platform_headers clean
