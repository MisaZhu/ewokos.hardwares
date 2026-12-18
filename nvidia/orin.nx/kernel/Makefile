# Capture this Makefile's dir before any include (MAKEFILE_LIST's last word
# changes once config.mk is pulled in).
KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS = mkos.lds.S

# shared machine headers (qcom8gen3_platform.h hand-off layout)
CFLAGS += -I../include

OS_IMG = kernel$(KERNEL_VARIANT).bin
OS_ELF = kernel$(KERNEL_VARIANT).elf

QEMU_CMD = qemu-system-aarch64
ARCH_CFLAGS = -Wa,-march=armv8-a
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
# ORIN_CORES stays the physical count / MPIDR table size.

include make.bsp
include $(EWOKOS_ROOT_DIR)/kernel/platform/${ARCH}/make.rule

# The high-half VMA offset must use this machine's RAM base.
ARCH_LD_FLAGS += --defsym=phys_base=$(RAM_BASE)

QEMU_ARGS += -kernel $(OS_IMG)

.PHONY: all asm run clean

all: $(OS_IMG)

asm:
	$(OBJDUMP) -D $(OS_ELF) > kernel.asm

run:
	@echo "Orin NX is a real board: deploy the EFI bundle to boot media."
	@echo "QEMU has no Tegra234 machine model."