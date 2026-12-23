# Orin Nano EFI boot bundle.
#
# Build kernel/ and system/ first.  This Makefile only validates those build
# products and packages them with the EFI application; it does not invoke
# either source tree's build targets.
#
# Deploy to the ESP (FAT32) of the boot medium (SD/USB/NVMe):
#   EFI/BOOT/BOOTAA64.EFI   <- BOOTAA64.EFI
#   orin/KERNEL.BIN         <- kernel.bin
#   orin/INITRAMFS.IMG      <- initramfs.img
# The loader also accepts orin/INITRAMFS.IMG.LZ4 (<- initramfs.img.lz4,
# tried before the plain image); deploy either one, not both.
#
# ---------------------------------------------------------------------------
# Boot-initramfs packing policy (MANDATORY):
#
#   The initramfs exists ONLY for:
#     1) processes strictly required to bring the system up (core/vfsd/sdfsd,
#        init, serial console/login/session, timer/pipe/null/ramfs daemons),
#        and
#     2) dependencies explicitly required by a specific test task.
#
#   Do NOT treat the initramfs as a copy of the full rootfs.  Do NOT pack GPU
#   firmware/cubins, llm, optional drivers, GUI/desktop assets or the full
#   tool set unless the current test task explicitly needs them.  For every
#   test image, start from the minimal boot set and add only the files the
#   named task needs; state that task and the extra files in the change/test
#   notes.  Full userland payloads belong on the persistent rootfs
#   (SD/NVMe/NFS), not in the boot RAMFS.
#
#   Keep the image as small as the task allows: every reserved RAMFS page is
#   unavailable to the page allocator.  Test-only minimal profiles (e.g. the
#   8MiB ext2 image built for memory experiments) must document what was
#   omitted and how to restore the full image.  The default recipe stages ONLY
#   the boot-essential baseline below; add test dependencies explicitly with
#   TASK_FILES="<path relative to SYSTEM_ROOT> ...", DEBUG_TOOLS="...",
#   WITH_DEBUG_TOOLS=1, or WITH_GPU=1.
# ---------------------------------------------------------------------------

KERNEL_INPUT = ../kernel/kernel.bin
SYSTEM_ROOT = ../system/build_aarch64

RAMFS_STAGING = build/initramfs
INITRAMFS_IMAGE = initramfs.img
# 16MB: the ext3 journal (-J size=4) needs room; mke2fs rejects a 4MB
# journal inside an 8MB filesystem.
INITRAMFS_MB ?= 16
# Default packaging boots the root filesystem from external media (the
# kernel.conf policy, normally rootfs=sd; init falls back to the boot RAMFS
# serial rescue console only if no persistent rootfs is available).
# SELF_ROOT=1 is an explicit TEST-ONLY override that rewrites the staged
# kernel.conf policy to rootfs=self, keeping the boot RAMFS as root and
# skipping switchroot; use it only for self-root RAMFS test images.
SELF_ROOT ?= 0

KERNEL_IMAGE = kernel.bin

# TASK-SPECIFIC additions copied as-is relative to SYSTEM_ROOT, e.g.
#   TASK_FILES="bin/llm drivers/orin.nano/ga10bd fs/kuda/ops.cubin"
# Files are staged at the same path under / in the initramfs.
TASK_FILES ?=
# TASK-SPECIFIC (GPU tests only): GA10B GPU firmware blobs (NVIDIA
# proprietary, extracted from the L4T nvidia-l4t-firmware deb).  Kept OUTSIDE
# the repo; packed into the ramfs at /fs/nvidia/ga10b (ga10bd --fw-dir
# default) only when WITH_GPU=1.
GPU_FW_DIR ?= /Users/tony/work/gpu-fw/ga10b
# TASK-SPECIFIC (GPU kernel tests only): nvcc sm_87 test kernels for
# `ga10bd compute` (/fs/kuda), packed only when WITH_GPU=1.
KUDA_CUBIN_DIR ?= ../../../../projects/kuda/cubin
# GPU task bundle: firmware blobs (/fs/nvidia/ga10b), cubins/kfatbins
# (/fs/kuda), ga10bd at /drivers/orin.nano/ga10bd and its /bin/ga alias.
# Off by default; the boot baseline only runs the idle gpud service.
WITH_GPU ?= 0

INIT_RAMFS_SOURCE = ../system/etc/init.ramfs.rd
# No /etc/init.rd is packed: default packaging boots the persistent rootfs from
# external media (init falls back to the serial rescue console on the boot
# RAMFS when no rootfs backend is available).
# Boot-essential baseline ONLY: init + core/vfsd/sdfsd/switchroot, serial
# console/login/session, and the daemons referenced by init.ramfs.rd.  Add
# task-specific binaries explicitly with TASK_FILES/DEBUG_TOOLS/WITH_GPU=1.
SYSTEM_FILES = \
	$(SYSTEM_ROOT)/etc/kernel/kernel.conf \
	$(SYSTEM_ROOT)/etc/passwd $(SYSTEM_ROOT)/etc/group \
	$(INIT_RAMFS_SOURCE) \
	$(SYSTEM_ROOT)/sbin/init $(SYSTEM_ROOT)/sbin/core \
	$(SYSTEM_ROOT)/sbin/vfsd $(SYSTEM_ROOT)/sbin/sdfsd \
	$(SYSTEM_ROOT)/sbin/switchroot $(SYSTEM_ROOT)/sbin/sessiond \
	$(SYSTEM_ROOT)/bin/ipcserv $(SYSTEM_ROOT)/bin/shell \
	$(SYSTEM_ROOT)/bin/login \
	$(SYSTEM_ROOT)/bin/session \
	$(SYSTEM_ROOT)/bin/bgrun \
	$(SYSTEM_ROOT)/drivers/orin.nano/uartd \
	$(SYSTEM_ROOT)/drivers/orin.nano/net \
	$(SYSTEM_ROOT)/drivers/orin.nano/pcied \
	$(SYSTEM_ROOT)/drivers/orin.nano/sdprobe \
	$(SYSTEM_ROOT)/drivers/orin.nano/usbhostd \
	$(SYSTEM_ROOT)/drivers/orin.nano/hid_keybd \
	$(SYSTEM_ROOT)/drivers/orin.nano/hid_moused \
	$(SYSTEM_ROOT)/drivers/orin.nano/fand \
	$(SYSTEM_ROOT)/drivers/orin.nano/gpud \
	$(SYSTEM_ROOT)/drivers/netd \
	$(SYSTEM_ROOT)/drivers/timerd \
	$(SYSTEM_ROOT)/drivers/piped $(SYSTEM_ROOT)/drivers/ramfsd \
	$(SYSTEM_ROOT)/drivers/nulld

# Optional inspection utilities (rescue shell / bring-up tests).  Empty by
# default: name only the tools the current test invokes, or set
# WITH_DEBUG_TOOLS=1 to stage the full bring-up list (~4MB).
DEBUG_TOOLS ?=
WITH_DEBUG_TOOLS ?= 0
FULL_DEBUG_TOOLS = mmio sysinfo svcinfo devcmd ps top dump elfinfo nvprobe \
	cat ls echo grep find head more wc df mount \
	uname pwd rm mkdir cp kill killall sleep date clear vi md5sum test reboot \
	filebench
ifeq ($(WITH_DEBUG_TOOLS),1)
ENGINE_DEBUG_TOOLS = $(FULL_DEBUG_TOOLS) $(DEBUG_TOOLS)
else
ENGINE_DEBUG_TOOLS = $(DEBUG_TOOLS)
endif
SYSTEM_FILES += $(addprefix $(SYSTEM_ROOT)/bin/,$(ENGINE_DEBUG_TOOLS))
ifeq ($(WITH_GPU),1)
SYSTEM_FILES += $(SYSTEM_ROOT)/drivers/orin.nano/ga10bd
endif

# GUI=1 packs the framebuffer GUI: the display stack (displaymand/fbdisplayd/
# fontd/consoled), the self-root GUI profile (/etc/init.rd, which init runs
# straight from the RAMFS) and the font/splash assets.  Build the system with
# `make gui` first.  Default 0 keeps the console-only bring-up image.
GUI ?= 0
ifeq ($(GUI),1)
SYSTEM_FILES += \
	$(SYSTEM_ROOT)/etc/init.rd \
	$(SYSTEM_ROOT)/drivers/displaymand \
	$(SYSTEM_ROOT)/drivers/fontd \
	$(SYSTEM_ROOT)/drivers/consoled \
	$(SYSTEM_ROOT)/drivers/orin.nano/fbdisplayd \
	$(SYSTEM_ROOT)/usr/system/fonts/system.ttf \
	$(SYSTEM_ROOT)/usr/system/fonts.json \
	$(SYSTEM_ROOT)/usr/system/icons/64bits.png
endif

# TASK-SPECIFIC (full-desktop RAMFS experiments only; NOT a normal test
# initramfs): X=1 packs the full xwin desktop.  Instead of the explicit
# bring-up file list, the ENTIRE built rootfs (basic + usb + gui + xwin +
# assets) is staged, so
# every desktop binary, theme, icon and font is present without enumerating
# the xwin asset closure by hand.  Build the system with `make x` first.
# Bulky app-only data Orin cannot use is trimmed (see the recipe).  X=1
# supersedes GUI=1 (the whole rootfs already contains the GUI stack).
X ?= 0

CC = aarch64-none-elf-gcc
LD = aarch64-none-elf-ld

LOADER_ELF = boot.elf
LOADER_EFI = BOOTAA64.EFI
LOADER_OBJ = main.o

LOADER_CFLAGS = -ffreestanding -fno-stack-protector -fno-stack-check \
	-fno-asynchronous-unwind-tables -fno-unwind-tables \
	-fPIE -fvisibility=hidden -mgeneral-regs-only -mstrict-align \
	-O2 -Wall -Wextra -I.
ifeq ($(WATCHDOG_TEST),1)
LOADER_CFLAGS += -DORIN_WATCHDOG_TEST
endif

LOADER_LDFLAGS = -T linker.ld -e efi_main

.PHONY: all efi kernel initramfs clean FORCE

all: $(LOADER_EFI) $(KERNEL_IMAGE) $(INITRAMFS_IMAGE)

efi: $(LOADER_EFI)
kernel: $(KERNEL_IMAGE)
initramfs: $(INITRAMFS_IMAGE)

$(KERNEL_IMAGE): FORCE
	@if [ ! -f "$(KERNEL_INPUT)" ]; then \
		echo "ERROR: missing $(KERNEL_INPUT)"; \
		echo "       from the repository root, build the kernel first: make -C machines/nvidia/orin.nano/kernel"; \
		exit 1; \
	fi
	cp -p "$(KERNEL_INPUT)" "$@"

ifeq ($(X),1)
# Full xwin desktop image: stage the whole built rootfs, then trim the bulky
# app-only data Orin cannot use -- no audio (data/sounds, usr/system/sounds),
# no books/games (data/), and the 10MB Chinese font system-cn.ttf (fontd loads
# fonts lazily on request, so dropping it only affects clients that ask for
# Chinese glyphs; the desktop uses the "system" font).  The ext3 image is sized
# to the trimmed content + 16MB margin (journal + metadata + growth).
$(INITRAMFS_IMAGE): FORCE
	@rm -rf "$(RAMFS_STAGING)"
	@mkdir -p "$(RAMFS_STAGING)"
	@cp -Rp "$(SYSTEM_ROOT)/." "$(RAMFS_STAGING)/"
	@rm -rf "$(RAMFS_STAGING)/data" "$(RAMFS_STAGING)/usr/system/sounds"
	@rm -f "$(RAMFS_STAGING)/usr/system/fonts/system-cn.ttf"
	@# The loader ramdisk budget is 128MB: heavy GL/media demos (apps/* dirs
	@# >1.5MB, bin/x files >1MB -- shadertoy/cubemap/sphere/balls/grass etc.)
	@# are test payloads, not boot/desktop essentials; they load via NFS.
	@for d in "$(RAMFS_STAGING)"/apps/*; do \
		kb=$$(du -sk "$$d" | cut -f1); \
		if [ "$$kb" -gt 1500 ]; then \
			echo "ramfs trim: $$d ($${kb}K)"; rm -rf "$$d"; \
		fi; \
	done
	@for f in "$(RAMFS_STAGING)"/bin/x/*; do \
		kb=$$(du -sk "$$f" | cut -f1); \
		if [ "$$kb" -gt 1024 ]; then \
			echo "ramfs trim: $$f ($${kb}K)"; rm -f "$$f"; \
		fi; \
	done
	@mkdir -p "$(RAMFS_STAGING)/home/misa" "$(RAMFS_STAGING)/home/root"
	# init.ramfs.rd is a machine etc SOURCE (not a build output), so the
	# whole-rootfs cp above does not carry it.  It is the boot bootstrap
	# (timerd/ramfsd/piped/nulld + USB HID + net) that init runs BEFORE the
	# self-root UI profile -- without it the desktop has no timers, /tmp or
	# keyboard/mouse.  Copy it explicitly, like the bring-up recipe does.
	@cp -p "$(INIT_RAMFS_SOURCE)" "$(RAMFS_STAGING)/etc/init.ramfs.rd"
	# GA10B firmware for g2dd's opt-in GPU bring-up (GA10B_ENABLE=1); the
	# directory lives outside the repository and is packed only when present.
	@if [ -d "$(GPU_FW_DIR)" ]; then \
		mkdir -p "$(RAMFS_STAGING)/fs/nvidia/ga10b"; \
		cp -p "$(GPU_FW_DIR)"/*.bin "$(GPU_FW_DIR)"/*.prod \
			"$(RAMFS_STAGING)/fs/nvidia/ga10b/"; \
	fi
	@# sm_87 test cubins (vectorAdd etc.), same as the bring-up recipe
	@if [ -d "$(KUDA_CUBIN_DIR)" ]; then \
		mkdir -p "$(RAMFS_STAGING)/fs/kuda"; \
		cp -p "$(KUDA_CUBIN_DIR)"/*.cubin "$(RAMFS_STAGING)/fs/kuda/"; \
	fi
	@mkdir -p "$(RAMFS_STAGING)/fs/kuda"
	@cp -p ../system/libs/ga10b/kernels/*.cubin "$(RAMFS_STAGING)/fs/kuda/"
	@if [ "$(SELF_ROOT)" = 1 ]; then \
		sed -i.bak -E 's/^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*[A-Za-z]+.*/rootfs = self/' \
			"$(RAMFS_STAGING)/etc/kernel/kernel.conf"; \
		rm -f "$(RAMFS_STAGING)/etc/kernel/kernel.conf.bak"; \
		grep -q '^rootfs = self' "$(RAMFS_STAGING)/etc/kernel/kernel.conf" || { \
			echo "ERROR: failed to force rootfs=self in kernel.conf"; exit 1; }; \
	else \
		grep -Eq '^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*(sd|usb|nvme|auto|net)' \
			"$(RAMFS_STAGING)/etc/kernel/kernel.conf" || { \
			echo "ERROR: default initramfs must boot rootfs from external media (not self)"; exit 1; }; \
	fi
	@mb=$$(du -sm "$(RAMFS_STAGING)" | cut -f1); mb=$$((mb + 16)); \
	 echo "==== staging full xwin rootfs ($${mb} MB) ===="; \
	 dd if=/dev/zero of="$@" bs=1k count=$$((mb * 1024)); \
	 mke2fs -t ext3 -b 4096 -I 128 -J size=4 "$@"; \
	 cd "$(RAMFS_STAGING)" && find . -type f | e2cp -ap -G0 -O0 -d "$(abspath $@):$(empty)/"
	@echo "==== $@ created (full xwin desktop rootfs) ===="
	@python3 mklz4.py "$@" "$@.lz4"
else
$(INITRAMFS_IMAGE): FORCE
	@missing=0; for f in $(SYSTEM_FILES); do \
		if [ ! -f "$$f" ]; then echo "ERROR: missing system output $$f"; missing=1; fi; \
	done; \
	for f in $(TASK_FILES); do \
		if [ ! -f "$(SYSTEM_ROOT)/$$f" ]; then \
			echo "ERROR: missing TASK_FILES entry $(SYSTEM_ROOT)/$$f"; missing=1; \
		fi; \
	done; if [ $$missing -ne 0 ]; then \
		echo "       from the repository root, build the system first: make -C machines/nvidia/orin.nano/system"; \
		exit 1; \
	fi
	@rm -rf "$(RAMFS_STAGING)"
	@mkdir -p "$(RAMFS_STAGING)/etc/kernel" "$(RAMFS_STAGING)/sbin" \
		"$(RAMFS_STAGING)/drivers/orin.nano" "$(RAMFS_STAGING)/drivers" \
		"$(RAMFS_STAGING)/bin"
	@cp -p "$(SYSTEM_ROOT)/etc/kernel/kernel.conf" "$(RAMFS_STAGING)/etc/kernel/"
	@if [ "$(SELF_ROOT)" = 1 ]; then \
		sed -i.bak -E 's/^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*[A-Za-z]+.*/rootfs = self/' \
			"$(RAMFS_STAGING)/etc/kernel/kernel.conf"; \
		rm -f "$(RAMFS_STAGING)/etc/kernel/kernel.conf.bak"; \
		grep -q '^rootfs = self' "$(RAMFS_STAGING)/etc/kernel/kernel.conf" || { \
			echo "ERROR: failed to force rootfs=self in kernel.conf"; exit 1; }; \
	else \
		grep -Eq '^[[:space:]]*rootfs[[:space:]]*=[[:space:]]*(sd|usb|nvme|auto|net)' \
			"$(RAMFS_STAGING)/etc/kernel/kernel.conf" || { \
			echo "ERROR: default initramfs must boot rootfs from external media (not self)"; exit 1; }; \
	fi
	@cp -p "$(SYSTEM_ROOT)/etc/passwd" "$(SYSTEM_ROOT)/etc/group" \
		"$(RAMFS_STAGING)/etc/"
	@cp -p "$(INIT_RAMFS_SOURCE)" "$(RAMFS_STAGING)/etc/init.ramfs.rd"
	@cp -p "$(SYSTEM_ROOT)/sbin/init" "$(SYSTEM_ROOT)/sbin/core" \
		"$(SYSTEM_ROOT)/sbin/vfsd" "$(SYSTEM_ROOT)/sbin/sdfsd" \
		"$(SYSTEM_ROOT)/sbin/switchroot" "$(SYSTEM_ROOT)/sbin/sessiond" \
		"$(RAMFS_STAGING)/sbin/"
	@cp -p "$(SYSTEM_ROOT)/bin/ipcserv" "$(SYSTEM_ROOT)/bin/shell" \
		"$(SYSTEM_ROOT)/bin/login" \
		"$(SYSTEM_ROOT)/bin/session" \
		"$(SYSTEM_ROOT)/bin/bgrun" \
		"$(RAMFS_STAGING)/bin/"
	@for t in $(ENGINE_DEBUG_TOOLS); do \
		cp -p "$(SYSTEM_ROOT)/bin/$$t" "$(RAMFS_STAGING)/bin/"; done
	@if [ -n "$(TASK_FILES)" ]; then \
		for f in $(TASK_FILES); do \
			dest="$(RAMFS_STAGING)/$$f"; \
			mkdir -p "$$(dirname "$$dest")"; \
			cp -p "$(SYSTEM_ROOT)/$$f" "$$dest"; \
		done; \
	fi
	@cp -p "$(SYSTEM_ROOT)/drivers/orin.nano/uartd" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/net" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/pcied" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/sdprobe" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/usbhostd" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/hid_keybd" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/hid_moused" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/fand" \
		"$(SYSTEM_ROOT)/drivers/orin.nano/gpud" \
		"$(RAMFS_STAGING)/drivers/orin.nano/"
	@cp -p "$(SYSTEM_ROOT)/drivers/netd" \
		"$(SYSTEM_ROOT)/drivers/timerd" \
		"$(SYSTEM_ROOT)/drivers/piped" "$(SYSTEM_ROOT)/drivers/ramfsd" \
		"$(SYSTEM_ROOT)/drivers/nulld" "$(RAMFS_STAGING)/drivers/"
	@if [ "$(WITH_GPU)" = 1 ]; then \
		cp -p "$(SYSTEM_ROOT)/drivers/orin.nano/ga10bd" \
			"$(RAMFS_STAGING)/drivers/orin.nano/"; \
		cp -p "$(SYSTEM_ROOT)/drivers/orin.nano/ga10bd" \
			"$(RAMFS_STAGING)/bin/ga"; \
		if [ -d "$(GPU_FW_DIR)" ]; then \
			mkdir -p "$(RAMFS_STAGING)/fs/nvidia/ga10b"; \
			cp -p "$(GPU_FW_DIR)"/*.bin "$(GPU_FW_DIR)"/*.prod \
				"$(RAMFS_STAGING)/fs/nvidia/ga10b/"; \
			echo "==== packed GA10B firmware from $(GPU_FW_DIR) ===="; \
		else \
			echo "NOTE: GPU_FW_DIR=$(GPU_FW_DIR) absent"; \
		fi; \
		mkdir -p "$(RAMFS_STAGING)/fs/kuda"; \
		if [ -d "$(KUDA_CUBIN_DIR)" ]; then \
			cp -p "$(KUDA_CUBIN_DIR)"/*.cubin "$(RAMFS_STAGING)/fs/kuda/"; \
		fi; \
		cp -p ../system/libs/ga10b/kernels/*.cubin "$(RAMFS_STAGING)/fs/kuda/"; \
		for k in ../system/libs/ga10b/kernels/*.kfatbin; do \
			if [ -f "$$k" ]; then cp -p "$$k" "$(RAMFS_STAGING)/fs/kuda/"; fi; \
		done; \
	else \
		echo "NOTE: WITH_GPU=0 -- GPU firmware/cubins/ga10bd not packed"; \
	fi
	@if [ "$(GUI)" = 1 ]; then \
		mkdir -p "$(RAMFS_STAGING)/usr/system/fonts" \
			"$(RAMFS_STAGING)/usr/system/icons"; \
		cp -p "$(SYSTEM_ROOT)/etc/init.rd" "$(RAMFS_STAGING)/etc/"; \
		cp -p "$(SYSTEM_ROOT)/drivers/displaymand" \
			"$(SYSTEM_ROOT)/drivers/fontd" \
			"$(SYSTEM_ROOT)/drivers/consoled" "$(RAMFS_STAGING)/drivers/"; \
		cp -p "$(SYSTEM_ROOT)/drivers/orin.nano/fbdisplayd" \
			"$(RAMFS_STAGING)/drivers/orin.nano/"; \
		cp -p "$(SYSTEM_ROOT)/usr/system/fonts/system.ttf" \
			"$(RAMFS_STAGING)/usr/system/fonts/"; \
		cp -p "$(SYSTEM_ROOT)/usr/system/fonts.json" \
			"$(RAMFS_STAGING)/usr/system/"; \
		cp -p "$(SYSTEM_ROOT)/usr/system/icons/64bits.png" \
			"$(RAMFS_STAGING)/usr/system/icons/"; \
	fi
	@dd if=/dev/zero of="$@" bs=1k count=$$(expr $(INITRAMFS_MB) \* 1024)
	@mke2fs -t ext3 -b 4096 -I 128 -J size=4 "$@"
	@cd "$(RAMFS_STAGING)" && find . -type f | e2cp -ap -G0 -O0 -d "$(abspath $@):$(empty)/"
	@echo "==== $@ created from prebuilt kernel/system outputs ===="
	@python3 mklz4.py "$@" "$@.lz4"
endif

$(LOADER_EFI): $(LOADER_ELF) mkpefi.py
	python3 mkpefi.py $(LOADER_ELF) $(LOADER_EFI) 10

$(LOADER_ELF): $(LOADER_OBJ) linker.ld
	$(LD) $(LOADER_OBJ) $(LOADER_LDFLAGS) -o $@

# Always rebuild the loader: WATCHDOG_TEST is a command-line variable make
# cannot track as a dependency, and a stale main.o would silently drop the
# -DORIN_WATCHDOG_TEST code.  The compile is cheap; correctness wins.
$(LOADER_OBJ): main.c efi.h FORCE
	$(CC) $(LOADER_CFLAGS) -c $< -o $@

clean:
	rm -f $(LOADER_OBJ) $(LOADER_ELF) $(LOADER_EFI) \
		$(KERNEL_IMAGE) $(INITRAMFS_IMAGE) $(INITRAMFS_IMAGE).lz4
	rm -rf build/initramfs

FORCE:
