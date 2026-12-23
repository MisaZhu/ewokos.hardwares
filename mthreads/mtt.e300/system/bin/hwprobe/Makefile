include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

HWPROBE_OBJS = $(ARCH)/hwprobe.o
HWPROBE = $(TARGET_DIR)/bin/hwprobe

$(HWPROBE): $(HWPROBE_OBJS) $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(HWPROBE_OBJS) -o $@ $(LDFLAGS) $(BSP_LFLAGS) -lz $(EWOK_LIBC)

clean:
	rm -f $(HWPROBE_OBJS) $(HWPROBE)

.PHONY: clean
