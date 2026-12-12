include config.mk

LDS = mkos.lds.S

OS_IMG = kernel7.img
OS_ELF = kernel7.elf


EWOKOS_ROOT_DIR = ../../../..
MACHINE=spacemit_k3

BSP_OBJS = bsp/sd.o bsp/timer.o bsp/irq.o bsp/uart.o bsp/hw_info_arch.o
ARCH_OBJS = bsp/fdt.o bsp/aia.o bsp/k3_image_header.o bsp/a100.o bsp/a100_trap.o

include $(EWOKOS_ROOT_DIR)/kernel/platform/riscv/make.rule

# A100 worker 内联 RVV 1.0 汇编与 Zicbom 缓存维护,需要 V/Zicbom 扩展
# (其余内核对象保持 rv64g)。
bsp/rv64/$(MACHINE)/a100.o: ARCH_CFLAGS += -march=rv64gcv_zicbom_zifencei