CLANG ?= /opt/homebrew/opt/llvm/bin/clang
LD_LLD ?= /opt/homebrew/Cellar/swift/6.4.3/Swift-6.4.xctoolchain/usr/bin/ld.lld
OBJCOPY ?= /opt/homebrew/opt/llvm/bin/llvm-objcopy
DTC ?= dtc

ROOTFS ?= ../../../system/build_riscv/k3/rootfs
SDK ?= ../../../system/build_riscv/k3
EWOK_LIBC ?= --start-group -lewoksys -lc -lgloss -lopenlibm --end-group

all: m-mode-firmware.bin k3-qemu.dtb

qemu-init: qemu_init.c
	$(CC) -march=rv64g_zifencei -mabi=lp64d -fno-builtin -fno-stack-protector -O2 -g -I$(SDK)/include -c qemu_init.c -o qemu_init.o
	mkdir -p $(ROOTFS)/sbin
	$(LD_LLD) --image-base=0x100 -Ttext=100 qemu_init.o -o $(ROOTFS)/sbin/boot -L$(SDK)/lib $(EWOK_LIBC)

m-mode-firmware.elf: m-mode-firmware.S m-mode-firmware.ld
	$(CLANG) --target=riscv64-unknown-elf -march=rv64g_zifencei -mabi=lp64d -ffreestanding -fno-stack-protector -c m-mode-firmware.S -o m-mode-firmware.o
	$(LD_LLD) -m elf64lriscv -T m-mode-firmware.ld -e _start m-mode-firmware.o -o $@

m-mode-firmware.bin: m-mode-firmware.elf
	$(OBJCOPY) -O binary $< $@

k3-qemu.dtb: k3-qemu.dts
	$(DTC) -I dts -O dtb -o $@ $<

clean:
	rm -f m-mode-firmware.o m-mode-firmware.elf m-mode-firmware.bin k3-qemu.dtb qemu_init.o

.PHONY: all qemu-init clean
