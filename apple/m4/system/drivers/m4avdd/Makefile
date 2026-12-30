include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include $(call m4inc,system/drivers/displayd) \
        $(call m4inc,system/bin) $(call m4inc,system/bin/hevc) -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/m4avdd
VPATH = $(SKU_SYSTEM)/drivers/m4avdd:$(M4_SYSTEM)/drivers/m4avdd

TASK_OBJS = $(OBJDIR)/m4avdd.o $(OBJDIR)/avd_h264.o \
        $(OBJDIR)/hevc_h265.o $(OBJDIR)/hevc_h2645.o
TASK = $(TARGET_DIR)/drivers/$(HW)/avdd

$(TASK): $(TASK_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libbsp.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(TASK_OBJS) -o $(TASK) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR)/avd_h264.o: $(call m4src,system/bin/avd_h264.c)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR)/hevc_h265.o: $(call m4src,system/bin/hevc/h265.c)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR)/hevc_h2645.o: $(call m4src,system/bin/hevc/h2645.c)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TASK_OBJS) $(TASK)
.PHONY: clean