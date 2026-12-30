include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SKU_INC_DIR) $(call m4inc,system/libs/agx/include) \
	$(call m4inc,system/libs/agx/src) \
	-I $(BUILD_DIR)/include -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/libs/agx
VPATH = $(SKU_SYSTEM)/libs/agx:$(M4_SYSTEM)/libs/agx

LIB_AGX_OBJS = $(OBJDIR)/src/agx_boot.o
AGX = $(TARGET_DIR)/lib/libagx.a

$(AGX): $(LIB_AGX_OBJS)
	@mkdir -p $(TARGET_DIR)/lib
	$(AR) rcs $(AGX) $(LIB_AGX_OBJS)
	mkdir -p $(TARGET_DIR)/include
	@for d in $(M4_SYSTEM)/libs/agx/include $(SKU_SYSTEM)/libs/agx/include; do \
		if [ -d $$d ]; then cp -r $$d/* $(TARGET_DIR)/include/; fi; \
	done

$(OBJDIR)/src/agx_boot.o: $(call m4src,system/libs/agx/src/agx_boot.c) \
		$(call m4src,system/libs/agx/src/agx_boot_blobs.h) \
		$(call m4src,system/libs/agx/src/agx_shaders_gen.h) \
		$(call m4src,system/libs/agx/src/agx_fs_shaders_gen.h) \
		$(call m4src,system/libs/agx/src/agx_kllm_shaders_gen.h) \
		$(call m4src,system/libs/agx/include/agx/agx.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(LIB_AGX_OBJS)
	rm -f $(AGX)

.PHONY: clean