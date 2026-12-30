include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)
PGLC_FE_DIR ?= $(ewokos)/projects/opengl/libs/gles/pglcompiler
LIB ?= $(TARGET_DIR)/lib/.gles_priv/libpglcompiler_be.a
OBJDIR = $(SKU_OBJ_ROOT)/libs/m4pglc

# Real-compile engine (FE glue + vendored Apple9 codegen + launch synthesis).
# The backend archive is self-contained: m4_pglc.o plus every agxcompiler
# object, so libGLESv2/libvulkan only need the shared FE archive alongside.
AGXC_DIR = $(M4_SYSTEM)/libs/agxcompiler
AGXC_LIB = $(TARGET_DIR)/lib/libagxcompiler.a

CFLAGS += -I$(PGLC_FE_DIR)/include -I$(SKU_INC_DIR) \
	$(call m4inc,system/libs/m4pglc) \
	-I$(AGXC_DIR) -I$(AGXC_DIR)/src/asahi/compiler \
	-I$(TARGET_DIR)/include -std=gnu11 -O2 $(SKU_CFLAGS)

# Named *_be.o so the merged archive never carries two members called
# m4_pglc.o (libagxcompiler.a has its own FE-glue m4_pglc.o).
OBJS = $(OBJDIR)/m4_pglc_be.o

.PHONY: all clean agxc

all: $(LIB)

$(OBJDIR)/m4_pglc_be.o: m4_pglc.c \
		$(call m4src,system/libs/m4pglc/m4_fs_kernels_gen.h) \
		$(SKU_INC_DIR)/m4_pgl.h \
		$(PGLC_FE_DIR)/include/pglcompiler.h $(PGLC_FE_DIR)/include/geom_raster_cs.h \
		$(AGXC_DIR)/m4_pglc.h $(AGXC_DIR)/m4_blob.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(AGXC_LIB): agxc
agxc:
	$(MAKE) -C $(AGXC_DIR) LIB=$(AGXC_LIB)

$(LIB): $(OBJS) $(AGXC_LIB)
	@mkdir -p $(dir $(LIB))
	@rm -f $(LIB) m4pglc_merge.mri
	@{ echo "CREATE $(LIB)"; \
	   echo "ADDMOD $(OBJS)"; \
	   echo "ADDLIB $(AGXC_LIB)"; \
	   echo "SAVE"; echo "END"; } > m4pglc_merge.mri
	$(AR) -M < m4pglc_merge.mri
	$(AR) s $(LIB)
	@rm -f m4pglc_merge.mri

clean:
	rm -rf $(OBJDIR)
	rm -f $(LIB) m4pglc_merge.mri
	-$(MAKE) -C $(AGXC_DIR) clean