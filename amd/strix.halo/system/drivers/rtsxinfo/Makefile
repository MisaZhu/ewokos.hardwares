include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

RTSXINFO_OBJ = $(ARCH)/rtsxinfo.o
RTSXINFO = $(TARGET_DIR)/drivers/$(HW)/rtsxinfo

$(RTSXINFO): $(RTSXINFO_OBJ) $(SDK_DIR)/lib/libbsp.a $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(RTSXINFO_OBJ) -o $(RTSXINFO) $(LDFLAGS) $(BSP_LFLAGS) -lsd $(EWOK_LIBC)

clean:
	rm -f $(RTSXINFO_OBJ) $(RTSXINFO)
