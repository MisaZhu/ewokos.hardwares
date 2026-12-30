include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/net
VPATH = $(SKU_SYSTEM)/drivers/net:$(M4_SYSTEM)/drivers/net

NET_OBJS = $(OBJDIR)/net.o
NET = $(TARGET_DIR)/drivers/$(HW)/net

$(NET): $(NET_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libbsp.a
	$(LD) -Ttext=100 $(NET_OBJS) -o $@ $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(NET_OBJS) $(NET)

.PHONY: clean