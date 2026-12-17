export HW=orangepi
export ARCH=arm
export ARCH_VER=v7

# Absolute path of this machine's system tree: a literal '~/work/ewokos'
# fallback breaks '-I$(DIR)/...' flags (no space after -I), since the shell
# only tilde-expands at word start, so the include path stays literal.
MAKEINC_DIR := $(dir $(lastword $(MAKEFILE_LIST)))
ifeq ($(ewokos),)
ewokos := $(shell cd $(MAKEINC_DIR)/../../.. && pwd)
endif

SYS_ROOT_DIR = ${ewokos}/system

SDK_DIR= $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
LDFLAGS += -L $(SDK_DIR)/lib
CFLAGS += -I include -I $(SDK_DIR)/include
CXXFLAGS += -I include -I $(SDK_DIR)/include

export BSP_LFLAGS= -lbsp -larch_orangepi
