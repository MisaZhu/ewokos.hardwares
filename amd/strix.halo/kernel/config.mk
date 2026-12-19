ifeq ($(ARCH),)
ARCH = x86
endif

ARCH_VER = x64
MACHINE = strix.halo

# Strix Halo (Ryzen AI Max+ 395) 基线。默认 pc: run/run-uefi 挂的是 legacy IDE,
# q35 没有 IDE 控制器, 走 AHCI 的变体由 run-q35/run-uefi-q35 显式传 -M q35。
# EPYC-Genoa 带 AVX-512, 用于 XSAVE 状态保存的验证。
QEMU_MACHINE = pc
QEMU_SMP_CORES ?= 8
QEMU_MEM ?= 2048
QEMU_CPU ?= EPYC-Genoa

LOAD_ADDRESS = 0x00100000

SMP=yes

# Capacity only: the actual core count is whatever the MADT probe reports and
# is clamped to this. The shared default of 16 would silently drop threads
# (MADT parsing truncates at CPU_MAX_CORES without a warning).
# sys_info_t embeds MAX_CORE_NUM-sized arrays, so kernel and userland must both
# see this value -- system/Makefile stages the same define into the SDK header.
ARCH_CFLAGS += -DMAX_CORE_NUM=64