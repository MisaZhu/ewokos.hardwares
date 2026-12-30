# Apple M4 MacBook Pro (14-inch, Mac16,1 / J604AP / T8132) SKU build
# configuration.  Included through apple/m4/skus/sku.mk by the SKU Makefile, every
# shared module Makefile, the kernel/efi builds and projects/make.inc's
# capability lookup.
export HW=macbookpro.m4
export ARCH=aarch64
export ARCH_VER=v8
export SKU=macbookpro

SKU_DIR := $(patsubst %/,%,$(abspath $(dir $(lastword $(MAKEFILE_LIST)))))
M4_DIR := $(patsubst %/,%,$(abspath $(SKU_DIR)/../..))
M4_SYSTEM := $(M4_DIR)/system
SKU_SYSTEM := $(SKU_DIR)
SKU_INC_DIR := $(M4_DIR)/include
SKU_BUILD := $(SKU_DIR)/build
# Object root: the shared pool compiles for both SKUs, so objects must never
# land in a plain $(ARCH) dir next to the sources (one SKU would link the
# other's .o, which make cannot detect from timestamps).
SKU_OBJ_ROOT = $(SKU_BUILD)/obj/$(ARCH)

ifeq ($(ewokos),)
export ewokos := $(shell cd $(M4_DIR)/../../.. && pwd)
endif

SYS_ROOT_DIR = $(ewokos)/system
SDK_DIR = $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
LDFLAGS += -L $(SDK_DIR)/lib
CFLAGS += -I include -I $(SDK_DIR)/include -I $(SKU_INC_DIR)
CXXFLAGS += -I include -I $(SDK_DIR)/include -I $(SKU_INC_DIR)

export BSP_LFLAGS = -lbsp -lagx

# Resolve a family-relative source file: SKU override first, shared pool
# second (only one of the two ever holds a given file).  SKU dirs mirror the
# shared system/ tree without the system/ prefix (drivers/, libs/, bin/).
m4src = $(firstword $(wildcard $(SKU_DIR)/$(patsubst system/%,%,$(1)) $(M4_DIR)/$(1)))
# -I flags for a family-relative directory, SKU override first.  Only dirs
# that exist are emitted, so a SKU without an override adds no empty path.
m4inc = $(addprefix -I,$(wildcard $(SKU_DIR)/$(patsubst system/%,%,$(1))) $(wildcard $(M4_DIR)/$(1)))

# SKU compile macro: make.rule resets CFLAGS, so modules re-append this
# after including it (the kernel/efi builds add it directly).
export SKU_CFLAGS = -DAPPLE_M4_MACBOOKPRO

# portablegl GPU path: same shared real-compile backend as the mini (fixed
# geometry/fullscreen kernels plus FE + libs/agxcompiler for arbitrary GLSL
# compute, e.g. the Vulkan GPU backend).  The backend needs the mesa FE
# archive (GLSL->NIR plus the util symbols its objects reference), so the
# frontend is built and merged on this SKU too.
export PGL_G3D=yes
export PGL_G3D_FRONTEND=yes
PGL_G3D_COMPILER_DIR := $(M4_SYSTEM)/libs/m4pglc
export PGL_G3D_COMPILER_DIR

# Shared-project capability hooks (platform-agnostic; projects/ carries no
# board-name branches).  The Apple9 GPU image and kllm/llm transport are the
# same as the T8132 baseline, so declare them as board capabilities instead
# of matching HW names in shared makefiles.
export BOARD_KUDA_LIB_DIR = $(SKU_SYSTEM)/libs/kuda
export BOARD_KLLM_SHARED_OPS = 1
export BOARD_KLLM_GPU_LIBS = -lkudabsp -lg2dclient
export BOARD_LLM_GPU_LIBS = -lkudabsp -lg2dclient

# libbsp backends that only exist on this SKU (paths relative to libs/bsp):
# the GL9755 SDXC reader and the SMC server shared with displayd/mtphid.
export BSP_SKU_OBJS = src/bsp_sdhci.o src/smc.o
export BSP_DISPLAYD_EXTRA = smc
# powerd runs the SMC server here and talks to libbsp.
export POWERD_CFLAGS = -DSMC_SERVER
export POWERD_LDFLAGS = -lbsp

# Firmware captured from this target (docs/firmware.md); git-ignored.
FIRMWARE_DIR = $(M4_DIR)/firmware/$(SKU)