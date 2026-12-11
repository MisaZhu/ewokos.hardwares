EWOKOS_ROOT_DIR ?= ../../../..
ARCH = rv64
MACHINE = zhihe_a210
ARCH_CFLAGS = -march=rv64imac_zicsr_zifencei -mabi=lp64 -I$(CURDIR)/../include

# The generic kernel is still compiled for RV64IMAC. Only trap save/restore
# and the opt-in user operator use vector instructions.
ARCH_CFLAGS += -DRV64_USER_VECTOR
# Retain kernel heap space above the 1152 MiB expanded DDR window.
# A smaller DMA/shm aperture lets a process hold the full quantized model.
ARCH_CFLAGS += -DMAX_USABLE_MEM_SIZE='(1536*MB)' -DCONTIG_PHY_RANGE_DEFAULT='(256*MB)'

OS_IMG = a210-ewokos.img
OS_ELF = a210-ewokos.elf
LDS = kernel.ld
BSP_OBJS = bsp/image.o bsp/bootinfo.o bsp/hw.o bsp/irq.o bsp/ramdisk.o

ifneq ($(MAKECMDGOALS),clean)
ifeq ($(strip $(ROOTFS)),)
$(error ROOTFS must name a read-only ext2 image for the A210 ramdisk)
endif
endif

include $(EWOKOS_ROOT_DIR)/kernel/platform/riscv/make.rule

$(call KERNEL_TO_ARCH_OBJ,bsp/ramdisk.o): $(ROOTFS)
$(call KERNEL_TO_ARCH_OBJ,bsp/ramdisk.o): CFLAGS += -DA210_ROOTFS='"$(abspath $(ROOTFS))"'
