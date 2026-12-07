CPU = rv64
# GUI display backend (ramfb): cocoa on macOS, gtk elsewhere. Overridable,
# e.g. QEMU_GUI_DISPLAY=none for headless monitor-screendump tests.
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
QEMU_GUI_DISPLAY ?= cocoa
else
QEMU_GUI_DISPLAY ?= gtk,show-menubar=off
endif
# 3G RAM: the 512MB rootfs loaded at 0xe0000000 must fit with headroom below
# the RAM top - with 2G it ends exactly at 0x100000000 and QEMU 11.x silently
# wedges before OpenSBI. The kernel still manages only its declared 128MB.
QEMU_FLAGS = -accel tcg,thread=multi -cpu $(CPU),zihintpause=true -M virt -smp 4 -m 3G -bios default -serial mon:stdio
# graphical output: ramfb scan-out programmed by fbdisplayd via fw_cfg, plus
# virtio-input devices for keybd/moused (virtio-mmio transports 0/1, IRQs 1/2)
QEMU_FLAGS += -device ramfb -display $(QEMU_GUI_DISPLAY)
QEMU_FLAGS += -device virtio-keyboard-device -device virtio-tablet-device
# root_riscv.img is packaged by `make sd` in ../system (porting.qemu-style
# raw ext2/ext3 image); path relative to this kernel dir, where QEMU runs.
QEMU_FLAGS += -device loader,file=../system/root_riscv.img,addr=0xe0000000
# -mabi must be explicit: some toolchains (e.g. xPack riscv-none-elf-gcc)
# default to rv32/ilp32, which conflicts with the rv64 -march.
ARCH_CFLAGS = -I ../arch/common/include  -march=rv64g_zifencei -mabi=lp64d 
ARCH=rv64

#----multi core(SMP)------
SMP=yes

DEBUG=no
