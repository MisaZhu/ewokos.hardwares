# Capture this Makefile's dir before any include (MAKEFILE_LIST's last word
# changes once config.mk is pulled in).
KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS = mkos.lds.S

# shared machine headers (qcom8gen3_platform.h)
CFLAGS += -I../include

ifeq ($(TEST_QEMU),1)
OS_IMG = kernel_qemu.bin
OS_ELF = kernel_qemu.elf
else
OS_IMG = kernel$(KERNEL_VARIANT).bin
OS_ELF = kernel$(KERNEL_VARIANT).elf
endif

QEMU_CMD = qemu-system-aarch64
ifeq ($(TEST_QEMU),1)
# QEMU smoke test backs 1GB of contiguous DRAM.
ARCH_CFLAGS = -Wa,-march=armv8-a -DMAX_USABLE_MEM_SIZE='(1ull*GB)'
else
# Direct-map VA window, NOT a RAM cap: sized to cover the real discontiguous
# DRAM span (16GB board: two banks + a 16GB hole = 32GB span) with headroom,
# so the generic kmalloc-window guard never trims real DRAM. The actual
# allocable top is derived from the UEFI memory map at boot.
ARCH_CFLAGS = -Wa,-march=armv8-a -DMAX_USABLE_MEM_SIZE='(64ull*GB)' \
	-DDMA_SHM_RANGE_DEFAULT='(2ull*GB)'
endif
QEMU_FLAGS = -M $(QEMU_MACHINE) -serial null -serial mon:stdio

# Absolute root derivation: a literal '~/work/ewokos' fallback breaks
# '-I$(DIR)/...' flags (no space after -I), since the shell only
# tilde-expands at word start.
ifeq ($(ewokos),)
ewokos := $(shell cd $(KERNEL_DIR)/../../../.. && pwd)
endif
EWOKOS_ROOT_DIR = $(ewokos)
FINAL_SYS_DIR = ../system

ARCH_LD_FLAGS = --defsym=start_address=$(LOAD_ADDRESS)
ifeq ($(PAGE_SIZE),16k)
ARCH_LD_FLAGS += --defsym=page_align_size=0x4000
else ifeq ($(PAGE_SIZE),64k)
ARCH_LD_FLAGS += --defsym=page_align_size=0x10000
else
ARCH_LD_FLAGS += --defsym=page_align_size=0x1000
endif

# Per-core SVC stacks are kmalloc'd at runtime for the ACTUAL core count
# (kernel.c _core_svc_stacks); the lds only keeps the shared _ap_boot_stack.
# QCOM8GEN3_CORES stays the physical count reported by get_cpu_cores().

include make.bsp
include $(EWOKOS_ROOT_DIR)/kernel/platform/${ARCH}/make.rule

# The high-half VMA offset must use this machine's (or test build's) RAM base.
ARCH_LD_FLAGS += --defsym=phys_base=$(RAM_BASE)

QEMU_ARGS += -kernel $(OS_IMG)
QEMU_ARGS += -drive file=$(FINAL_SYS_DIR)/root_$(ARCH).img,if=none,id=hd0 \
	-device virtio-blk-device,drive=hd0

.PHONY: all asm run clean

all: $(OS_IMG)


asm:
	$(OBJDUMP) -D $(OS_ELF) > kernel.asm

run:
	@echo "QCOM8GEN3 is a real board: put the kernel image and rootfs on the boot media."
	@echo "QEMU has no sc8280xp machine model."
