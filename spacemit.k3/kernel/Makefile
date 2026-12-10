include config.mk

LDS_QEMU = mkos.lds.qemu.S
LDS = mkos.lds.S

OS_IMG = kernel7.img
OS_ELF = kernel7.elf
OS_QEMU_IMG = kernel7.qemu.img
OS_QEMU_ELF = kernel7.qemu.elf

QEMU_CMD = qemu-system-riscv64

EWOKOS_ROOT_DIR = ../../..
MACHINE=spacemit_k3

BSP_OBJS = bsp/sd.o bsp/timer.o bsp/irq.o bsp/uart.o bsp/hw_info_arch.o
ARCH_OBJS = bsp/fdt.o bsp/aia.o

include $(EWOKOS_ROOT_DIR)/kernel/platform/riscv/make.rule