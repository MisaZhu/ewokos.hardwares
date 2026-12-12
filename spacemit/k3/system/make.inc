export HW=k3
export ARCH=riscv

ifeq ($(ewokos),)
# ':=' captures MAKEFILE_LIST at parse time; a deferred '=' re-expands at
# recipe time when lastword(MAKEFILE_LIST) is a generated .d file, resolving
# the root to the wrong directory (same fix as projects/make.inc).
export ewokos := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../../../..)
endif

SYS_ROOT_DIR = ${ewokos}/system

SDK_DIR= $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
LDFLAGS += -L $(SDK_DIR)/lib
CFLAGS += -I include -I $(SDK_DIR)/include
CXXFLAGS += -I include -I $(SDK_DIR)/include

CFLAGS += -march=rv64g_zifencei -mabi=lp64d
CXXFLAGS += -march=rv64g_zifencei -mabi=lp64d
CFLAGS += -Wno-error=implicit-function-declaration -Wno-error=int-conversion
CXXFLAGS += -Wno-error=implicit-function-declaration -Wno-error=int-conversion

export BSP_LFLAGS= -lbsp -larch_k3
