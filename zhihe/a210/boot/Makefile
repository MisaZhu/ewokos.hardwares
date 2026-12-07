CROSS_COMPILE ?= riscv64-unknown-elf-
CC = $(CROSS_COMPILE)gcc
LD = $(CROSS_COMPILE)ld
OBJCOPY = $(CROSS_COMPILE)objcopy

ARCH_FLAGS = -march=rv64imac_zicsr -mabi=lp64 -mcmodel=medany
PROBE_FLAGS = -ffreestanding -fno-stack-protector -fno-pic -fno-pie \
              -msmall-data-limit=0 -Wall -Wextra -Werror -O2

.PHONY: all clean
all: a210-probe.img

entry.o: entry.S
	$(CC) $(ARCH_FLAGS) -c $< -o $@

probe.o: probe.c
	$(CC) $(ARCH_FLAGS) $(PROBE_FLAGS) -std=c11 -c $< -o $@

a210-probe.elf: entry.o probe.o probe.ld
	$(LD) --no-relax -T probe.ld -o $@ entry.o probe.o

a210-probe.img: a210-probe.elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -f entry.o probe.o a210-probe.elf a210-probe.img
