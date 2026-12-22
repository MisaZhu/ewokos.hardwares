#----- NVIDIA Jetson Orin NX / Orin Nano (Tegra234 / T234, Cortex-A78AE) -----
ARCH        = aarch64
ARCH_VER    = v8

# The board boots through NVIDIA's on-board EDK2 UEFI firmware (no U-Boot).
# ../efi/BOOTAA64.EFI places the kernel at this physical address and jumps
# to its first byte; the kernel is linked with .init at the same physical
# address and with its high-half VMA offset by RAM_BASE.
# Tegra234 DRAM starts at 0x80000000; like Linux, the kernel Image is placed
# at RAM base + 512KB (0x80080000), with the 64KB bootinfo page just below it
# and the low 512KB (0x80000000..0x8007ffff) left as the firmware/boot gap.
LOAD_ADDRESS = 0x80080000
RAM_BASE     = 0x80000000

QEMU_MACHINE = orin.nx

#----multi core(SMP)------
# Core topology is discovered at runtime from the firmware DTB /cpus nodes
# (6 cores on Orin Nano / NX 8GB, 8 cores on NX 16GB).  `make SMP=no`
# produces kernel_up.bin in its own object directory (orin.nx_up).
CFLAGS += -DORIN_BOARD
# TEST-only hardware watchdog (WATCHDOG=1): arm SBSA WDT early in kernel boot.
# Removable; default off.  See README "Test watchdog".
ifeq ($(WATCHDOG),1)
CFLAGS += -DORIN_WATCHDOG_TEST
endif
ifeq ($(SMP),)
SMP=yes
endif
ifeq ($(SMP),no)
MACHINE = orin.nx_up
KERNEL_VARIANT = 
else
MACHINE = orin.nx
KERNEL_VARIANT =
endif

# Tegra234 supports 4K/16K/64K granules. 16K matches the other aarch64
# ports (raspi5/machine.virt/8gen3).
PAGE_SIZE=16k
