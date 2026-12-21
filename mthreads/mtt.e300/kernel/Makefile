# MThreads MTT E300 (M1000) kernel build.
# Output: kernel.bin (Linux ARM64 Image header, U-Boot `booti` compatible)
# or kernel_up.bin for `make SMP=no`.
KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS = mkos.lds.S

CFLAGS += -I../include

OS_IMG = kernel$(KERNEL_VARIANT).bin
OS_ELF = kernel$(KERNEL_VARIANT).elf

# Direct-map VA window, NOT a RAM cap: covers every E300 module variant
# (16/32/64GB); the real allocable top comes from the device-tree memory node.
ARCH_CFLAGS = -Wa,-march=armv8-a -DMAX_USABLE_MEM_SIZE='(64ull*GB)' \
	-DDMA_SHM_RANGE_DEFAULT='(2ull*GB)'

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

include make.bsp
include $(EWOKOS_ROOT_DIR)/kernel/platform/${ARCH}/make.rule

# The high-half VMA offset must use this machine's RAM base.
ARCH_LD_FLAGS += --defsym=phys_base=$(RAM_BASE)

.PHONY: all asm run clean

all: $(OS_IMG)

asm:
	$(OBJDUMP) -D $(OS_ELF) > kernel.asm

run:
	@echo "MTT E300 is a real board: load kernel.bin via U-Boot tftpboot + booti."
	@echo "QEMU has no m1000 machine model."
