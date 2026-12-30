# apple/m4/system/libs/agxcompiler - the Apple9 GPU compute compiler
# (vendored GravityLinux engine + FE glue + launch-blob synthesis), shared
# by both SKUs (the engine is board-independent).
#
# What is here: the GravityLinux Apple9 compute engine (src/asahi/compiler,
# see VENDORED.txt for the pin + the 2 documented FE-compat patches), the
# host-proven FE GLSL->NIR->Apple9 glue (m4_pglc.c), the launch-blob
# synthesizer (m4_blob.c) and port/ - the EwokOS mesa_config.h (raspi5 v3d
# port + HAVE_OPENGL) plus assert.h/syslog.h shims and the host-oracle
# host_config.h.
#
# What is NOT here: the GLSL->NIR frontend (shared, lives in
# projects/opengl/libs/gles/pglcompiler; reached through PGLC_FE_DIR) and the
# kuda BSP runtime (../kuda, consumes the packed m4k images, never compiles).
#
# Who builds it: the kudacc m4 host backend (projects/kudacc/Makefile
# bin/kudacc-m4) drives this Makefile in host-oracle mode:
#   $(MAKE) -C <here> -f Makefile -f port/host_deps.mk \
#     HOST_SHADER_DIR=<here>/port PGLC_FE_DIR=<pglcompiler> \
#     OBJDIR=<out>/backend LIB=<out>/libbackend.a CC=clang ...
# Command-line OBJDIR/LIB/CC/CFLAGS override the device defaults below, the
# same mechanism the raspi5 v3dcompiler host flow uses.  The device mode
# (plain `make`, SDK toolchain from sku.mk) produces libagxcompiler.a for
# any on-device compiler consumer; the m4 BSP image path does not need it.
include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

# Shared GLSL->NIR frontend (headers + vendored mesa core).
PGLC_FE_DIR ?= $(ewokos)/projects/opengl/libs/gles/pglcompiler

LIB ?= $(TARGET_DIR)/lib/libagxcompiler.a

PORT_DIR = port
OBJDIR   = $(SKU_OBJ_ROOT)/libs/agxcompiler

AC = src/asahi/compiler

# === include order ==========================================================
# port/ first (assert.h #include_next shim, syslog.h shadow), stub/ next so
# util/shader_stats.h + poly/cl/libpoly.h win over any FE namesake, then the
# engine dirs.  -Isrc resolves the upstream-style "asahi/..." and
# "compiler/libcl/libcl.h" includes; the FE mesa tree supplies util/,
# compiler/nir, mesa/main exactly as the frontend itself is built with.
AGX_INC = \
	-I$(PORT_DIR) \
	-Istub \
	-I. \
	-I$(AC) \
	-I$(AC)/gen \
	-Isrc/asahi/isa \
	-Isrc \
	-I$(PGLC_FE_DIR)/include \
	-I$(PGLC_FE_DIR)/mesa/include \
	-I$(PGLC_FE_DIR)/mesa/src \
	-I$(PGLC_FE_DIR)/mesa/src/compiler \
	-I$(PGLC_FE_DIR)/mesa/src/compiler/glsl \
	-I$(PGLC_FE_DIR)/mesa/src/compiler/nir \
	-I$(PGLC_FE_DIR)/mesa/src/mesa \
	-I$(PGLC_FE_DIR)/mesa/src/mesa/main \
	-I$(PGLC_FE_DIR)/mesa/src/util \
	-I$(TARGET_DIR)/include
AGX_FORCEINC = -include $(PORT_DIR)/mesa_config.h

# -w: vendored third-party engine.  -DNDEBUG MUST match the shared frontend
# (nir.h swaps the validator externs for no-op inlines under NDEBUG; a
# mismatch leaves undefined nir_validate_* references at link).  -std=gnu11
# appended LAST overrides make.rule's -std=c99.  The glue is C, not C++:
# agx_nir_options is a C99 designated-initializer static const.
CFLAGS := $(AGX_INC) $(AGX_FORCEINC) $(CFLAGS) $(SKU_CFLAGS) -w -DNDEBUG -std=gnu11

# === sources ================================================================
# Engine: every .c except agx_nir_lower_texture.c (graphics texture lowering,
# pulls libagx.h; unreachable from agx_compile_apple9_tiny).
ENGINE_C = $(filter-out $(AC)/agx_nir_lower_texture.c,$(wildcard $(AC)/*.c))
GEN_C    = $(AC)/gen/agx_opcodes.c $(AC)/gen/agx_nir_algebraic.c
ISA_C    = src/asahi/isa/agx2_disasm.c
STUB_C   = stub/poly_stub.c
GLUE_C   = m4_pglc.c m4_blob.c

SRCS_C = $(ENGINE_C) $(GEN_C) $(ISA_C) $(STUB_C) $(GLUE_C)
OBJS   = $(SRCS_C:%.c=$(OBJDIR)/%.o)

.PHONY: all clean

all: $(LIB)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIB): $(OBJS)
	@mkdir -p $(dir $(LIB))
	$(AR) rcs $(LIB) $(OBJS)

clean:
	rm -rf $(OBJDIR)
	rm -f $(LIB)