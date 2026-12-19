include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

CCPINFO_OBJ = $(ARCH)/ccpinfo.o
CCPINFO = $(TARGET_DIR)/drivers/$(HW)/ccpinfo

$(CCPINFO): $(CCPINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(CCPINFO_OBJ) -o $(CCPINFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(CCPINFO_OBJ) $(CCPINFO)
