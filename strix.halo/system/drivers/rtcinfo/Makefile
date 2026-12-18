include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

RTCINFO_OBJ = $(ARCH)/rtcinfo.o
RTCINFO = $(TARGET_DIR)/drivers/$(HW)/rtcinfo

$(RTCINFO): $(RTCINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(RTCINFO_OBJ) -o $(RTCINFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(RTCINFO_OBJ) $(RTCINFO)
