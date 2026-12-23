# hardwares/mthreads/mtt.e300/system/libs/m1compiler - M1000 portablegl backend.
#
# precompiled-kernel matching backend for the MTT E300 M1000 GPU: maps the
# fixed portablegl geometry compute kernels onto the captured MUSA pgl_m1 job
# bundle and emits a g2d_pgl_program_blob_t header with an m1 mode trailer.
include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

.DEFAULT_GOAL := all

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)
PGLC_FE_DIR ?= $(ewokos)/projects/opengl/libs/gles/pglcompiler
LIB ?= $(TARGET_DIR)/lib/.gles_priv/libpglcompiler_be.a
STAGE_INC = $(TARGET_DIR)/include

OBJDIR = $(ARCH)
CFLAGS += -I$(PGLC_FE_DIR)/include -I$(SYS_DIR)/gui/libs/g2dclient/include -I$(STAGE_INC)

OBJS = $(OBJDIR)/m1_pglc.o
HDRS = $(STAGE_INC)/pglcompiler.h $(STAGE_INC)/geom_raster_cs.h $(STAGE_INC)/geom_raster_tile_cs.h

.PHONY: all clean
all: $(LIB) $(HDRS)

$(STAGE_INC)/%.h: $(PGLC_FE_DIR)/include/%.h
	@mkdir -p $(dir $@)
	cp $< $@

$(OBJDIR)/m1_pglc.o: m1_pglc.c $(PGLC_FE_DIR)/include/pglcompiler.h $(PGLC_FE_DIR)/include/geom_raster_cs.h $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIB): $(OBJS)
	@mkdir -p $(dir $@)
	$(AR) rcs $(LIB) $(OBJS)

clean:
	rm -rf $(OBJDIR)
	rm -f $(LIB)
