# Apple M4 family kernel build, shared by both SKUs.
# Select the board with SKU=macmini|macbookpro (or HW=macmini.m4|macbookpro.m4);
# objects are keyed by MACHINE ($(HW) + variant) so the two boards never
# share a .o, and the images land right here in kernel/ (the last-built SKU
# owns kernel.bin; build kernel and efi back-to-back with the same SKU).
include ../skus/sku.mk
# The kernel is freestanding: drop the userspace SDK flags that the SKU
# make.inc appends for system modules.  config.mk, make.bsp and the platform
# make.rule supply everything the kernel needs.
CFLAGS =
CXXFLAGS =
LDFLAGS =

KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS = mkos.lds.S

CFLAGS += -I$(SKU_INC_DIR) $(SKU_CFLAGS)

KERNEL_OUT = .
OS_IMG = $(KERNEL_OUT)/kernel$(KERNEL_VARIANT).bin
OS_ELF = $(KERNEL_OUT)/kernel$(KERNEL_VARIANT).elf

# Direct-map VA window (not a RAM cap): covers the real DRAM span above 1TiB
# with headroom; actual allocable top comes from the UEFI memory map.
ifeq ($(TEST_QEMU),1)
ARCH_CFLAGS = -Wa,-march=armv8-a -DMAX_USABLE_MEM_SIZE='(1ull*GB)'
else
ARCH_CFLAGS = -Wa,-march=armv8-a -DMAX_USABLE_MEM_SIZE='(16ull*GB)'
endif

EWOKOS_ROOT_DIR = $(ewokos)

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

ARCH_LD_FLAGS += --defsym=phys_base=$(RAM_BASE)

.PHONY: all asm run clean

all: $(OS_IMG)

asm:
	$(OBJDUMP) -D $(OS_ELF) > $(KERNEL_OUT)/kernel.asm

run:
	@echo "Apple M4 boards are real hardware: deploy via the EFI loader on the ESP."