# MacBook Pro keyboard backlight daemon (SKU-private).
include ../../../sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include $(call m4inc,kernel/bsp) \
	-std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/kbdlightd
TASK_OBJS = $(OBJDIR)/kbdlightd.o
TASK = $(TARGET_DIR)/drivers/$(HW)/kbdlightd

$(TASK): $(TASK_OBJS) $(BUILD_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(TASK_OBJS) -o $(TASK) $(LDFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TASK_OBJS) $(TASK)

.PHONY: clean