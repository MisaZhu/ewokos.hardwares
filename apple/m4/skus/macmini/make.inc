# Apple M4 Mac mini (Mac16,10 / J773g / T8132) SKU build configuration.
# Included through apple/m4/skus/sku.mk by the SKU Makefile, every shared module
# Makefile, the kernel/efi builds and projects/make.inc's capability lookup.
export HW=m4
export ARCH=aarch64
export ARCH_VER=v8
export SKU=macmini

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
export SKU_CFLAGS =

# portablegl GPU path: fixed geometry/fullscreen kernels map to the Apple9
# kernels precompiled into libagx; any other GLSL compute source (the Vulkan
# GPU backend) is compiled for real by the shared FE + libs/agxcompiler,
# merged into the m4pglc backend archive.
export PGL_G3D=yes
export PGL_G3D_FRONTEND=yes
PGL_G3D_COMPILER_DIR := $(SKU_SYSTEM)/libs/m4pglc
export PGL_G3D_COMPILER_DIR

# libbsp backends that only exist on this SKU (paths relative to libs/bsp).
export BSP_SKU_OBJS = src/bsp_m4_kllm.o
# displayd-derived bsp objects beyond the common set (smc on the MacBook Pro).
export BSP_DISPLAYD_EXTRA =
# powerd: the mini has no SMC server and needs no libbsp at link time.
export POWERD_CFLAGS =
export POWERD_LDFLAGS =

# Firmware captured from this target (docs/firmware.md); git-ignored.
FIRMWARE_DIR = $(M4_DIR)/firmware/$(SKU)