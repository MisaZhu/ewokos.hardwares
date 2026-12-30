include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
TARGET = $(TARGET_DIR)/drivers/$(HW)/wland

OBJDIR = $(SKU_OBJ_ROOT)/drivers/wlan
VPATH = $(SKU_SYSTEM)/drivers/wlan:$(M4_SYSTEM)/drivers/wlan:$(SKU_SYSTEM)/drivers/displayd:$(M4_SYSTEM)/drivers/displayd

CFLAGS += $(SKU_CFLAGS)
BASE_CFLAGS = $(CFLAGS) $(call m4inc,system/drivers/wlan) \
        -I $(BUILD_DIR)/include -I $(SYS_DIR)/network/libs/socket/include
LDFLAGS = -L $(BUILD_DIR)/lib

WLAN_OBJS = \
	$(OBJDIR)/main.o \
	$(OBJDIR)/m4_wifi.o \
	$(OBJDIR)/m4_wlan_fw.o \
	$(OBJDIR)/brcm/command.o \
	$(OBJDIR)/utils/config.o \
	$(OBJDIR)/utils/log.o \
	$(OBJDIR)/utils/utils.o \
	$(OBJDIR)/utils/pbkdf2.o \
	$(OBJDIR)/utils/skb.o \
	$(OBJDIR)/plat_smc.o \
	$(OBJDIR)/plat_asc.o \
	$(OBJDIR)/plat_rtkit.o \
	$(OBJDIR)/plat_m4_plat.o \
	$(OBJDIR)/plat_m4_dart.o \
	$(OBJDIR)/plat_adt_stub.o \
	$(OBJDIR)/plat_kboot_stub.o \
	$(OBJDIR)/plat_iova.o
PLAT_OBJS = $(filter $(OBJDIR)/plat_%,$(WLAN_OBJS))

$(TARGET): $(WLAN_OBJS) $(BUILD_DIR)/lib/libewoksys.a \
		$(BUILD_DIR)/lib/libbsp.a $(BUILD_DIR)/lib/libtinyjson.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(WLAN_OBJS) -o $@ $(LDFLAGS) -ltinyjson $(BSP_LFLAGS) $(EWOK_LIBC)
	@mkdir -p $(TARGET_DIR)/etc/wlan
	@if [ ! -f $(TARGET_DIR)/etc/wlan/network.json ]; then \
		cp $(call m4src,system/drivers/wlan/network.json) $(TARGET_DIR)/etc/wlan/; \
	fi
	@chmod 0777 $(TARGET_DIR)/etc/wlan
	@chmod 0666 $(TARGET_DIR)/etc/wlan/network.json

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(BASE_CFLAGS) -c $< -o $@

# displayd-derived platform objects (smc/asc/rtkit/... resolve through VPATH).
PLAT_CFLAGS = $(CFLAGS) -I $(BUILD_DIR)/include \
        $(call m4inc,system/drivers/displayd) $(call m4inc,kernel/bsp) -std=gnu11

$(PLAT_OBJS): $(OBJDIR)/plat_%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(PLAT_CFLAGS) -c $< -o $@

clean:
	rm -f $(WLAN_OBJS) $(TARGET)

.PHONY: clean