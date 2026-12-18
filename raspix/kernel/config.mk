ifeq ($(ARCH),)
ARCH = aarch64
endif

#-----raspberry arm config----------
ifeq ($(ARCH),arm)
ARCH		  = arm
ARCH_VER	  = v7
QEMU_MACHINE  = raspi2b
#LOAD_ADDRESS  = 0x10000 #for qemu
LOAD_ADDRESS = 0x8000 #for real hw
BASE_ADDRESS = 0x80000000
#-----raspberry aarch64 config----------
else
ARCH		  = aarch64
ARCH_VER	  = v8
LOAD_ADDRESS  = 0x80000
BASE_ADDRESS  = 0x4000000000
QEMU_MACHINE  = raspi3b
endif

#----multi core(SMP)------
SMP=yes
# pi3/pi4 have 4 cores; what get_cpu_cores() reports.  Per-core SVC stacks
# are kmalloc'd at boot from the actual core count (aarch64).
CPU_CORES=4

#raspix 1~4 don't support PAGE_SIZE=16k
#PAGE_SIZE=64k
PAGE_SIZE=4k
