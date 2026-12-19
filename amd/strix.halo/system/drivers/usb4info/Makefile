include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

USB4INFO_OBJ = $(ARCH)/usb4info.o
USB4INFO = $(TARGET_DIR)/drivers/$(HW)/usb4info

$(USB4INFO): $(USB4INFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(USB4INFO_OBJ) -o $(USB4INFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(USB4INFO_OBJ) $(USB4INFO)
