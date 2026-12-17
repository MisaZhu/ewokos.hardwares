ifeq ($(ARCH),)
export ARCH=aarch64
endif

ifeq ($(ARCH),arm)
export ARCH_VER=v7
endif

# Absolute path of this machine's tree: a literal '~/work/ewokos' fallback
# breaks '-I$(DIR)/...' flags (no space after -I), since the shell only
# tilde-expands at word start, so the include path stays literal.
MAKEINC_DIR := $(dir $(lastword $(MAKEFILE_LIST)))
ifeq ($(ewokos),)
ewokos := $(shell cd $(MAKEINC_DIR)/../../.. && pwd)
endif

export BSP_LFLAGS= -lbsp -larch_bcm283x

ifeq ($(HW),)
export HW=raspix
endif

EWOKOS_ROOT_DIR = $(ewokos)
SYS_ROOT_DIR = $(EWOKOS_ROOT_DIR)/system
SYS_BUILD_DIR = $(SYS_ROOT_DIR)/build


include $(SYS_ROOT_DIR)/platform/$(ARCH)/make.rule

SDK_DIR= $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
LDFLAGS += -L $(SDK_DIR)/lib
CFLAGS += -I include -I $(SDK_DIR)/include
CXXFLAGS += -I include -I $(SDK_DIR)/include
