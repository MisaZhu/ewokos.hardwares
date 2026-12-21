#----- MThreads MTT E300 (M1000 "Changjiang", AIMODULE reference board) -----
ARCH        = aarch64
ARCH_VER    = v8

# U-Boot 2025.04 `booti` loads the ARM64 Image at kerneladdr=0x810200000
# (verified in the stock firmware environment) and the kernel is linked there.
# The Image header carries text_offset=0 and flags BIT(3), so U-Boot keeps the
# image at its load address instead of relocating it to DRAM base.
LOAD_ADDRESS = 0x810200000
RAM_BASE     = 0x802000000

# U-Boot on this SoC does not provide a QEMU machine model; the name only
# produces a clear error from `make run`.
QEMU_MACHINE = mtt-e300

# Bring-up starts single-core (README porting notes); `make SMP=yes` builds the
# PSCI secondary-core kernel in its own object directory (e300).
ifeq ($(SMP),)
SMP=no
endif
CFLAGS += -DMTT_E300_BOARD
ifeq ($(SMP),no)
MACHINE = e300_up
KERNEL_VARIANT = _up
else
MACHINE = e300
KERNEL_VARIANT =
endif

# Cortex-A78 (DT compatible "arm,cortex-a78") supports 16K granules; matches
# the existing aarch64 ports and the lightly used 16K kernel path.
PAGE_SIZE=16k
