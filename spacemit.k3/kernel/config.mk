ARCH = rv64
ARCH_CFLAGS += -march=rv64g_zifencei -mabi=lp64d -I../include
ARCH_CFLAGS += -DKERNEL_BASE=0x100000000ULL
ARCH_CFLAGS += -DMAX_USABLE_MEM_SIZE=17179869184ULL
ARCH_CFLAGS += -Wno-error=implicit-function-declaration -Wno-error=int-conversion

QEMU_CMD ?= qemu-system-riscv64
QEMU_FLAGS = -M spacemit-k3 -smp 8 -m 2G -nographic -serial mon:stdio
QEMU_FLAGS += -bios ../tools/m-mode-firmware.bin
QEMU_FLAGS += -device loader,file=../tools/k3-qemu.dtb,addr=0x138000000
QEMU_FLAGS += -device loader,file=../../../system/build_riscv/k3/rootfs.ext3,addr=0x130000000

SMP=yes
DEBUG=yes
