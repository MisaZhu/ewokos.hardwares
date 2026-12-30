#----- Apple M4 family (T8132): Mac mini (Mac16,10) / MacBook Pro (Mac16,1) -----
# HW (m4 / macbookpro.m4) comes from the SKU make.inc through ../skus/sku.mk.
ARCH        = aarch64
ARCH_VER    = v8

# The machine boots through U-Boot EFI (m1n1 + gravity) -> BOOTAA64.EFI.
# The loader copies KERNEL.BIN to APPLE_M4_KERNEL_PHYS and jumps to its first
# byte. .init is linked at the same physical address and the high-half VMA
# offset follows RAM_BASE (phy_offset).
ifeq ($(TEST_QEMU),1)
LOAD_ADDRESS = 0x48080000
RAM_BASE     = 0x40000000
CFLAGS += -DAPPLE_M4_QEMU_TEST
else
LOAD_ADDRESS = 0x10011384000
RAM_BASE     = 0x10001384000
endif

# No QEMU machine model for Apple silicon; name only produces a clear error.
QEMU_MACHINE = apple-m4

# Real-board kernel defaults to 10-core SMP (kernel.bin); `make SMP=no` still
# produces the single-core kernel_up.bin variant in $(HW)_up.  The offline
# QEMU validation variant keeps the UP build unless explicitly overridden.
ifeq ($(TEST_QEMU),1)
SMP=no
endif
ifeq ($(SMP),)
SMP=yes
endif
CFLAGS += -DAPPLE_M4_BOARD
CFLAGS += -DAPPLE_M4_LOAD_ADDRESS=$(LOAD_ADDRESS)
ifeq ($(TEST_QEMU),1)
MACHINE = $(HW)_qemu
KERNEL_VARIANT = _qemu
else ifeq ($(SMP),no)
MACHINE = $(HW)_up
KERNEL_VARIANT = _up
else
MACHINE = $(HW)
KERNEL_VARIANT =
endif

# Apple silicon runs Linux with 16K pages; EwokOS uses the same granule.
PAGE_SIZE=16k