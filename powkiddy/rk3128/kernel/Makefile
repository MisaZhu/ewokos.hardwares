# Capture this Makefile's dir before any include (MAKEFILE_LIST's last word
# changes once config.mk is pulled in).
KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS_QEMU = mkos.lds.qemu.S
LDS = mkos.lds.S

OS_IMG = kernel7.img
OS_ELF = kernel7.elf
OS_QEMU_IMG = kernel7.qemu.img
OS_QEMU_ELF = kernel7.qemu.elf

QEMU_CMD = qemu-system-aarch64

# Absolute root derivation: a literal '~/work/ewokos' fallback breaks
# '-I$(DIR)/...' flags (no space after -I), since the shell only
# tilde-expands at word start.
ifeq ($(ewokos),)
ewokos := $(shell cd $(KERNEL_DIR)/../../../.. && pwd)
endif
EWOKOS_ROOT_DIR = $(ewokos)

include make.bsp
include $(EWOKOS_ROOT_DIR)/kernel/platform/arm/make.rule
