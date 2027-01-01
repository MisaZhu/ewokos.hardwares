# Apple M4 family UEFI loader / bootstrap initramfs build, shared by both
# SKUs.  Select the board with SKU=macmini|macbookpro (or HW=macmini.m4|
# macbookpro.m4); main.c carries the board differences behind
# APPLE_M4_MACBOOKPRO.  Outputs land right here in efi/ (loader objects stay
# SKU-keyed in obj/$(SKU)); the bundle reflects the last-built SKU, so build
# kernel and efi back-to-back with the same SKU.
#
# Toolchain: aarch64-none-elf-gcc in PATH.
#   loader    -> BOOTAA64.EFI (reads \EFI\EWOKOS\KERNEL.BIN + INITRAMFS.IMG)
#   kernel    -> KERNEL.BIN
#   initramfs -> INITRAMFS.IMG (minimal bootstrap that mounts the NVMe rootfs)
include ../skus/sku.mk

CC = aarch64-none-elf-gcc
LD = aarch64-none-elf-ld

LOADER_CFLAGS = -ffreestanding -fno-stack-protector -fno-stack-check \
	-fno-asynchronous-unwind-tables -fno-unwind-tables -fshort-wchar \
	-fPIE -fvisibility=hidden -mgeneral-regs-only -mstrict-align \
	-O2 -Wall -Wextra -I. -I$(SKU_INC_DIR) $(SKU_CFLAGS)
LOADER_LDFLAGS = -T linker.ld -e efi_main

KERNEL_INPUT ?= ../kernel/kernel.bin
# System rootfs: the SKU `final` staging dir when present, otherwise the
# direct basic_sys/desktop_sys output under system/build_aarch64/$(HW)/rootfs.
# Keep the nested $(if)/$(firstword) on one line: macOS make 3.81 misparses
# backslash continuations inside nested function calls.
SYSTEM_ROOT_CANDIDATES = $(wildcard $(SKU_DIR)/build_$(ARCH)) $(wildcard $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)/rootfs)
SYSTEM_ROOT ?= $(if $(firstword $(SYSTEM_ROOT_CANDIDATES)),$(firstword $(SYSTEM_ROOT_CANDIDATES)),$(SKU_DIR)/build_$(ARCH))
EFI_OUT = .
OBJDIR = obj/$(SKU)
RAMFS_STAGING = $(EFI_OUT)/initramfs
INITRAMFS_MB ?= 16
INITRAMFS_IMAGE = $(EFI_OUT)/INITRAMFS.IMG
BOOTAA64 = $(EFI_OUT)/BOOTAA64.EFI
KERNEL_BIN = $(EFI_OUT)/KERNEL.BIN

BOOTSTRAP_FILES = \
	$(SYSTEM_ROOT)/etc/kernel/kernel.conf \
	$(SYSTEM_ROOT)/etc/passwd $(SYSTEM_ROOT)/etc/group \
	$(SYSTEM_ROOT)/etc/init.ramfs.rd \
	$(SYSTEM_ROOT)/sbin/init $(SYSTEM_ROOT)/sbin/core \
	$(SYSTEM_ROOT)/sbin/vfsd $(SYSTEM_ROOT)/sbin/sdfsd \
	$(SYSTEM_ROOT)/sbin/switchroot $(SYSTEM_ROOT)/sbin/sessiond \
	$(SYSTEM_ROOT)/bin/ipcserv $(SYSTEM_ROOT)/bin/shell \
	$(SYSTEM_ROOT)/bin/login $(SYSTEM_ROOT)/bin/session \
	$(SYSTEM_ROOT)/bin/bgrun \
	$(SYSTEM_ROOT)/drivers/timerd $(SYSTEM_ROOT)/drivers/piped \
	$(SYSTEM_ROOT)/drivers/ramfsd $(SYSTEM_ROOT)/drivers/nulld \
	$(SYSTEM_ROOT)/drivers/$(HW)/ttyd

.PHONY: all loader bundle kernel initramfs clean FORCE

all: bundle

loader: $(BOOTAA64)

bundle: $(BOOTAA64) $(KERNEL_BIN) $(INITRAMFS_IMAGE)

kernel: $(KERNEL_BIN)

initramfs: $(INITRAMFS_IMAGE)

$(BOOTAA64): $(OBJDIR)/loader.elf mkpefi.py
	python3 mkpefi.py $< $@ 10

$(OBJDIR)/loader.elf: $(OBJDIR)/main.o linker.ld
	@mkdir -p $(dir $@)
	$(LD) $< $(LOADER_LDFLAGS) -o $@

$(OBJDIR)/main.o: main.c efi.h \
		$(SKU_INC_DIR)/apple_m4_platform.h $(M4_DIR)/kernel/bsp/fb_font.h
	@mkdir -p $(dir $@)
	$(CC) $(LOADER_CFLAGS) -c $< -o $@

$(KERNEL_BIN): FORCE
	@if [ ! -f "$(KERNEL_INPUT)" ]; then \
		echo "ERROR: missing $(KERNEL_INPUT) (build kernel first)"; exit 1; \
	fi
	cp -p "$(KERNEL_INPUT)" "$@"

$(INITRAMFS_IMAGE): FORCE
	@missing=0; for f in $(BOOTSTRAP_FILES); do \
		if [ ! -f "$$f" ]; then echo "ERROR: missing system output $$f"; missing=1; fi; \
	done; if [ $$missing -ne 0 ]; then \
		echo "       build the system first: make -C hardwares/apple/m4/skus/$(SKU) basic_sys"; \
		exit 1; \
	fi
	@rm -rf "$(RAMFS_STAGING)"
	@mkdir -p "$(RAMFS_STAGING)/etc/kernel" "$(RAMFS_STAGING)/sbin" \
		"$(RAMFS_STAGING)/bin" "$(RAMFS_STAGING)/drivers/$(HW)"
	@cp -p "$(SYSTEM_ROOT)/etc/kernel/kernel.conf" "$(RAMFS_STAGING)/etc/kernel/"
	@cp -p "$(SYSTEM_ROOT)/etc/passwd" "$(SYSTEM_ROOT)/etc/group" "$(RAMFS_STAGING)/etc/"
	@cp -p "$(SYSTEM_ROOT)/etc/init.ramfs.rd" "$(RAMFS_STAGING)/etc/init.ramfs.rd"
	@cp -p "$(SYSTEM_ROOT)/sbin/init" "$(SYSTEM_ROOT)/sbin/core" \
		"$(SYSTEM_ROOT)/sbin/vfsd" "$(SYSTEM_ROOT)/sbin/sdfsd" \
		"$(SYSTEM_ROOT)/sbin/switchroot" "$(SYSTEM_ROOT)/sbin/sessiond" \
		"$(RAMFS_STAGING)/sbin/"
	@cp -p "$(SYSTEM_ROOT)/bin/ipcserv" "$(SYSTEM_ROOT)/bin/shell" \
		"$(SYSTEM_ROOT)/bin/login" "$(SYSTEM_ROOT)/bin/session" \
		"$(SYSTEM_ROOT)/bin/bgrun" \
		"$(RAMFS_STAGING)/bin/"
	@cp -p "$(SYSTEM_ROOT)/drivers/timerd" "$(SYSTEM_ROOT)/drivers/piped" \
		"$(SYSTEM_ROOT)/drivers/ramfsd" "$(SYSTEM_ROOT)/drivers/nulld" \
		"$(RAMFS_STAGING)/drivers/"
	@cp -p "$(SYSTEM_ROOT)/drivers/$(HW)/ttyd" "$(RAMFS_STAGING)/drivers/$(HW)/"
	@dd if=/dev/zero of="$@" bs=1k count=$$(expr $(INITRAMFS_MB) \* 1024) 2>/dev/null
	@mke2fs -t ext3 -b 4096 -I 128 -J size=4 "$@" >/dev/null
	@cd "$(RAMFS_STAGING)" && find . -type f | e2cp -ap -G0 -O0 -d "$(abspath $@):$(empty)/"
	@echo "==== $(INITRAMFS_IMAGE) created from prebuilt kernel/system outputs (bootstrap) ===="

clean:
	rm -f $(BOOTAA64) $(KERNEL_BIN) $(INITRAMFS_IMAGE)
	rm -rf obj $(RAMFS_STAGING)

FORCE: