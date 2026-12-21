include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

UARTD_OBJS = $(ARCH)/uartd.o
UARTD = $(TARGET_DIR)/drivers/e300/uartd

$(UARTD): $(UARTD_OBJS) $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(UARTD_OBJS) -o $@ $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(UARTD_OBJS) $(UARTD)

.PHONY: clean
