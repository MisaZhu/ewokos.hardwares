include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/m4soundd
VPATH = $(SKU_SYSTEM)/drivers/m4soundd:$(M4_SYSTEM)/drivers/m4soundd

TASK_OBJS = $(OBJDIR)/m4soundd.o
TASK = $(TARGET_DIR)/drivers/$(HW)/m4soundd

$(TASK): $(TASK_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libbsp.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(TASK_OBJS) -o $@ $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TASK_OBJS) $(TASK)

.PHONY: clean