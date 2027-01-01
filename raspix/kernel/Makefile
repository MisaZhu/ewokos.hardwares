# Capture this Makefile's dir before any include (MAKEFILE_LIST's last word
# changes once config.mk is pulled in).
KERNEL_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
include config.mk

LDS_QEMU = mkos.lds.qemu.S
LDS = mkos.lds.S

ifeq ($(ARCH), aarch64)
	OS_IMG = kernel8.img
	OS_ELF = kernel8.elf
	QEMU_CMD = qemu-system-aarch64
	ARCH_CFLAGS = -Wa,-march=armv8-a
	QEMU_FLAGS = -M $(QEMU_MACHINE) -serial null -serial mon:stdio
else
	OS_IMG = kernel7.img
	OS_ELF = kernel7.elf
	QEMU_CMD = qemu-system-arm
	QEMU_FLAGS = -M $(QEMU_MACHINE) -serial mon:stdio
	ARCH_CFLAGS = -march=armv7ve
	#QEMU_ARGS += -device loader,file=$(OS_IMG),addr=$(LOAD_ADDRESS)
endif

# Absolute root derivation: a literal '~/work/ewokos' fallback breaks
# '-I$(DIR)/...' flags (no space after -I), since the shell only
# tilde-expands at word start.
ifeq ($(ewokos),)
ewokos := $(shell cd $(KERNEL_DIR)/../../.. && pwd)
endif
EWOKOS_ROOT_DIR = $(ewokos)
MACHINE = raspix
FINAL_SYS_DIR = ../system

ifeq ($(QEMU_DISPLAY_OPTS),cocoa)
QEMU_FLAGS += -display cocoa
endif


ARCH_LD_FLAGS = --defsym=start_address=$(LOAD_ADDRESS)
ARCH_LD_FLAGS += --defsym=base_address=$(BASE_ADDRESS)
ifeq ($(PAGE_SIZE),16k)
ARCH_LD_FLAGS += --defsym=page_align_size=0x4000
else ifeq ($(PAGE_SIZE),64k)
ARCH_LD_FLAGS += --defsym=page_align_size=0x10000
else
ARCH_LD_FLAGS += --defsym=page_align_size=0x1000
endif

# Per-core SVC stacks are kmalloc'd at runtime for the ACTUAL core count
# (kernel.c _core_svc_stacks); the lds only keeps the shared _ap_boot_stack
# (arm v7 secondaries keep stacking downward inside the existing slots).
# RASPIX_CPU_CORES is the physical count reported by get_cpu_cores().
CFLAGS += -DRASPIX_CPU_CORES=$(CPU_CORES)

include make.bsp
include $(EWOKOS_ROOT_DIR)/kernel/platform/${ARCH}/make.rule

QEMU_ARGS += -kernel $(OS_IMG)
QEMU_ARGS += -sd $(FINAL_SYS_DIR)/root_$(ARCH).img
# The raspi machines expose a dwc2 root port but attach no default USB
# devices; give the guest a keyboard and mouse for usbhostd/hid_* (x profile).
QEMU_ARGS += -device usb-kbd -device usb-mouse
# No emulated onboard NIC on the raspi machines (the real Pi's Ethernet is
# the LAN9514, itself a USB device): networking rides usb-net (CDC ECM) on
# the dwc2 root port, claimed by usbhostd and bridged to /dev/eth0 by
# usbnetd. Same default forwards as porting.qemu: ssh 2222->22, http
# 8080->80, https 8443->443.
QEMU_HOSTFWD ?= hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:8080-:80,hostfwd=tcp:127.0.0.1:8443-:443
ifeq ($(strip $(QEMU_HOSTFWD)),)
QEMU_NETDEV ?= user,id=net0
else
QEMU_NETDEV ?= user,id=net0,$(QEMU_HOSTFWD)
endif
QEMU_ARGS += -netdev $(QEMU_NETDEV) -device usb-net,netdev=net0

asm:
	$(OBJDUMP) -D $(BUILD_DIR)/$(OS_ELF) > $(BUILD_DIR)/kernel.asm

run: 
	$(QEMU_CMD) $(QEMU_FLAGS) $(QEMU_ARGS)

runasm: 
	$(QEMU_CMD) $(QEMU_FLAGS) $(QEMU_ARGS) -d in_asm

debug:
	$(QEMU_CMD) $(QEMU_FLAGS) -gdb tcp::26000 -S $(QEMU_ARGS)

debugasm:
	$(QEMU_CMD) $(QEMU_FLAGS) -d in_asm -gdb tcp::26000 -S $(QEMU_ARGS)

gdb: 
	echo "target remote :26000" > /tmp/gdbinit
	arm-none-eabi-gdb $(BUILD_DIR)/$(OS_ELF) -x /tmp/gdbinit
	#gdb-multiarch $(BUILD_DIR)/$(OS_ELF) -x /tmp/gdbinit #for ubuntu 18.04 without arm-none-eabi-gdb
