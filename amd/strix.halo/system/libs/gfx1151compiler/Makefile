# hardwares/amd/strix.halo/system/libs/gfx1151compiler - gfx1151 portablegl backend.
#
# This machine carries precompiled gfx1151 compute kernels rather than a full
# GLSL->ISA compiler.  The backend implements the <pglcompiler.h> contract and
# emits the standard g2d_pgl_program_blob_t wire blob plus a gfx1151 trailer
# carrying the AMDGPU compute resource registers.
#
# Built by projects/opengl/libs/gles/Makefile and MRI-merged into libGLESv2.a:
#   $(MAKE) -C $(PGL_G3D_COMPILER_DIR) LIB=<.gles_priv/libpglcompiler_be.a> \
#           PGLC_FE_DIR=<pglcompiler>
include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

.DEFAULT_GOAL := all

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)
PGLC_FE_DIR ?= $(ewokos)/projects/opengl/libs/gles/pglcompiler
LIB ?= $(TARGET_DIR)/lib/.gles_priv/libpglcompiler_be.a

OBJDIR = $(ARCH)
CFLAGS += -I$(PGLC_FE_DIR)/include -I$(SYS_DIR)/gui/libs/g2dclient/include -I$(TARGET_DIR)/include

OBJS = $(OBJDIR)/gfx1151_pglc.o
HDRS = $(TARGET_DIR)/include/pglcompiler.h $(TARGET_DIR)/include/geom_raster_cs.h

.PHONY: all clean
all: $(LIB) $(HDRS)

$(TARGET_DIR)/include/%.h: $(PGLC_FE_DIR)/include/%.h
	@mkdir -p $(dir $@)
	cp $< $@

$(OBJDIR)/gfx1151_pglc.o: gfx1151_pglc.c ocean_gfx1151.h gfx1151_kernels.h vk_gfx1151_kernels.h $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIB): $(OBJS)
	@mkdir -p $(dir $@)
	$(AR) rcs $(LIB) $(OBJS)

clean:
	rm -rf $(OBJDIR)
	rm -f $(LIB)
