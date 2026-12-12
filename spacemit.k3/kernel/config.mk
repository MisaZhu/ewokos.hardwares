ARCH = rv64
ARCH_CFLAGS += -march=rv64g_zifencei -mabi=lp64d -I../include
ARCH_CFLAGS += -DKERNEL_BASE=0x100000000ULL
ARCH_CFLAGS += -DMAX_USABLE_MEM_SIZE=17179869184ULL
ARCH_CFLAGS += -DRISCV_MAX_VLEN_1024
ARCH_CFLAGS += -Wno-error=implicit-function-declaration -Wno-error=int-conversion


SMP=yes
FPU_RVV_CTX=yes
DEBUG=yes
