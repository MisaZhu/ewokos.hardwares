include ../../../sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)
PGLC_FE_DIR ?= $(ewokos)/projects/opengl/libs/gles/pglcompiler
LIB ?= $(TARGET_DIR)/lib/.gles_priv/libpglcompiler_be.a
OBJDIR = $(SKU_OBJ_ROOT)/libs/m4pglc

CFLAGS += -I$(PGLC_FE_DIR)/include -I$(SKU_INC_DIR) \
	$(call m4inc,system/libs/m4pglc) \
	-I$(TARGET_DIR)/include -std=gnu11 -O2 $(SKU_CFLAGS)

OBJS = $(OBJDIR)/m4_pglc.o

.PHONY: all clean

all: $(LIB)

$(OBJDIR)/m4_pglc.o: m4_pglc.c \
		$(call m4src,system/libs/m4pglc/m4_fs_kernels_gen.h) \
		$(SKU_INC_DIR)/m4_pgl.h \
		$(PGLC_FE_DIR)/include/pglcompiler.h $(PGLC_FE_DIR)/include/geom_raster_cs.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIB): $(OBJS)
	@mkdir -p $(dir $(LIB))
	$(AR) rcs $(LIB) $(OBJS)

clean:
	rm -rf $(OBJDIR)
	rm -f $(LIB)