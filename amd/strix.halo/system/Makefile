include make.inc

# default to parallel build; sub-makes share the jobserver via $(MAKE)
ifeq ($(MAKELEVEL),0)
ifeq ($(filter -j%,$(MAKEFLAGS)),)
NPROCS := $(shell sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)
MAKEFLAGS += -j$(NPROCS)
endif
endif

EWOKOS_ROOT_DIR = $(ewokos)
SYS_ROOT_DIR = ${EWOKOS_ROOT_DIR}/system
INST_DIR = /usr/local/ewokos
BUILD_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
MACHINE_BUILD_DIR = build
TARGET_DIR = $(BUILD_DIR)/rootfs

HW_KERNEL_DIR = ../kernel

EXTRA_APPS_DIR = $(EWOKOS_ROOT_DIR)/extra.apps

export BSP_LFLAGS = -lbsp

all: x
	@echo "all done."

include $(SYS_ROOT_DIR)/platform/make.inc

basic: basic_sys
	@$(MAKE) final

network: network_sys
	@$(MAKE) final

gui: gui_sys
	@$(MAKE) final

x: x_sys
	@$(MAKE) final

# 平台头文件暂存: x86_platform.h 及其包含的 ACPI/IOMMU/MSI-X 公共头,
# 与 kernel_heads 暂存的共享 sysinfo.h 配对使用
platform_headers:
	mkdir -p $(BUILD_DIR)/include
	cp ../include/*.h $(BUILD_DIR)/include/

# sys_info_t embeds MAX_CORE_NUM-sized arrays, so kernel and userland must
# agree on it.  The arch make.rule assigns CFLAGS with '=', discarding any -D
# that make.inc added, so the board value is applied to the staged SDK header
# instead: every userland compile includes that copy.  Must match
# kernel/config.mk's -DMAX_CORE_NUM.
MAX_CORE_NUM ?= 64
board_abi: kernel_heads
	@if ! grep -q '^#define MAX_CORE_NUM $(MAX_CORE_NUM)$$' $(BUILD_DIR)/include/sysinfo.h; then \
		sed -i 's/^#define MAX_CORE_NUM .*/#define MAX_CORE_NUM $(MAX_CORE_NUM)/' \
			$(BUILD_DIR)/include/sysinfo.h; \
		echo "board_abi: staged sysinfo.h MAX_CORE_NUM=$(MAX_CORE_NUM)"; \
	fi

basic_sys: board_abi ewok_heads platform_headers
	rm -f $(BUILD_DIR)/lib/libbsp.a
	mkdir -p $(TARGET_DIR)/drivers/$(HW)
	$(MAKE) -C libs
	$(MAKE) -C $(SYS_ROOT_DIR)/basic
	$(MAKE) -C drivers basic
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/basic/kernel ${TARGET_DIR}/etc/
	@cp -Rp etc/$(PROFILE)/. ${TARGET_DIR}/etc/

gui_sys: basic_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/gui
	$(MAKE) -C drivers gui
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/gui/. ${TARGET_DIR}/etc/
# Intel BT firmware blobs (ibt-*.sfi / *.ddc for AX211/AX411/BE202) are
# user-supplied (linux-firmware): drop them under firmware/intel/ here and
# they land at /usr/lib/firmware/intel/ in the rootfs for bsp_usbbt.
	@mkdir -p ${TARGET_DIR}/usr/lib/firmware
	@if [ -d firmware ]; then cp -Rp firmware/. ${TARGET_DIR}/usr/lib/firmware/; fi

network_sys: gui_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/network
	$(MAKE) -C drivers network
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/network/. ${TARGET_DIR}/etc/

x_sys: network_sys
	$(MAKE) -C $(SYS_ROOT_DIR)/xwin
	@mkdir -p ${TARGET_DIR}/etc
	@cp -Rp etc/xwin/. ${TARGET_DIR}/etc/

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

ifeq ($(FS),)
FS=ext3
endif

# etc profile: basic = VGA/GOP console (real hardware), qemu = serial console
# (headless regression).  Only the packed /etc differs; binaries are identical.
ifeq ($(PROFILE),)
PROFILE=basic
endif

# rootfs 镜像大小 (MB): 单一镜像同时服务 hdd 引导 (内核直读, 可持久化)
# 与 ISO/UEFI 引导 (整个拷入内存盘)。镜像必须容纳整棵 staging 树:
# 不足时 debugfs 把写不下的文件留成稀疏零块 inode (如 /bin/shell 全零),
# 启动到 exec 即挂死。mkimage.py 现在在块耗尽时直接报错。内存盘路径的
# 上限随可用 RAM 缩放 (512MB RAM 时代约 128MB; 大内存机器可放宽)。
ifeq ($(ROOTFS_MB),)
ROOTFS_MB=512
endif

SD = root_$(ARCH).img
# 成像自 staging (FINAL_DIR)。staging 为空时尝试跑 final 从
# $(BUILD_DIR)/rootfs 同步 (final 会消费该目录); 两者皆无则明确报错 ——
# 首次构建请先 `make all`。
sd:
	@if [ -z "$$(ls -A $(FINAL_DIR) 2>/dev/null)" ]; then \
		if [ ! -d "$(BUILD_DIR)/rootfs" ]; then \
			echo "ERROR: no rootfs staging ('$(FINAL_DIR)' empty and '$(BUILD_DIR)/rootfs' missing) -- run 'make all' first"; \
			exit 1; \
		fi; \
		$(MAKE) final; \
	fi
	@if [ -z "$$(ls -A $(FINAL_DIR) 2>/dev/null)" ]; then \
		echo "ERROR: rootfs staging '$(FINAL_DIR)' is empty -- run 'make all' first"; \
		exit 1; \
	fi
	@echo "\n====building ${FS} rootfs image===="
	@python3 ../tools/mkimage.py rootfs $(FINAL_DIR) ${SD} $(ROOTFS_MB) $(FS)
	@echo "==== rootfs image created ====\n"

# Bootstrap initramfs for the initramfs -> switchroot -> NVMe rootfs flow.
# Packed from the built staging rootfs (BUILD_DIR/rootfs, or FINAL_DIR when
# already finalized); GRUB/UEFI deploy it as ROOTFS.IMG.
INITRAMFS_MB ?= 16
INITRAMFS_OUT ?= initramfs.img
initramfs:
	@STAGE="$(BUILD_DIR)/rootfs"; \
	if [ ! -f "$$STAGE/sbin/init" ]; then STAGE="$(FINAL_DIR)"; fi; \
	../tools/mkinitramfs.sh "$$STAGE" "$(INITRAMFS_OUT)" "$(INITRAMFS_MB)"

# ISO 与 hdd 共用同一 rootfs 镜像 (root_x86.img); sd-iso 保留为兼容别名
SD_ISO = root_$(ARCH).img
sd-iso:
	@$(MAKE) --no-print-directory sd SD=${SD_ISO} ROOTFS_MB=256

# Forward to the kernel run target, mirroring porting.qemu.  The x86
# kernel run depends on $(OS_HDD), and kernel.hdd needs root_$(ARCH).img
# produced by this dir's sd target (the kernel side has no rule for that
# image), so run sd first, then forward.
run: sd
	$(MAKE) -C $(HW_KERNEL_DIR) run
