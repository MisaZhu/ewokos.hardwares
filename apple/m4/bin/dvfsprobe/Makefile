# dvfsprobe - standalone DVFS probe / P-state tool (not a driver daemon).
# Shared by both SKUs; objects are SKU-keyed like every other family module
# and the binary lands in the staged rootfs /bin (init.rd runs `dvfsprobe set`).
include ../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I $(SKU_INC_DIR) $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/bin/dvfsprobe
OBJS = $(OBJDIR)/dvfsprobe.o
TARGET = $(TARGET_DIR)/bin/dvfsprobe

$(TARGET): $(OBJS) $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(OBJS) -o $(TARGET) $(LDFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: clean