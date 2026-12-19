include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I ../../../include -I $(BUILD_DIR)/include

KMSG_OBJ = $(ARCH)/kmsg.o
KMSG = $(TARGET_DIR)/drivers/$(HW)/kmsg

$(KMSG): $(KMSG_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(KMSG_OBJ) -o $(KMSG) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(KMSG_OBJ) $(KMSG)
