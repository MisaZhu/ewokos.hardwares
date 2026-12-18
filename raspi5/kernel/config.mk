#-----raspberry pi 5 (BCM2712) aarch64 config----------
ARCH        = aarch64
ARCH_VER    = v8

# firmware loads kernel8.img at 0x80000
LOAD_ADDRESS = 0x80000

# upstream QEMU has no raspi5 machine model yet, keep the name for
# a clear error message; this port targets real hardware.
QEMU_MACHINE = raspi5b

#----multi core(SMP)------
SMP=yes
# BCM2712 has 4 A76 cores; what get_cpu_cores() reports.  Per-core SVC
# stacks are kmalloc'd at boot from the actual core count.
CPU_CORES=4

#PAGE_SIZE=4k
PAGE_SIZE=16k
#PAGE_SIZE=64k
