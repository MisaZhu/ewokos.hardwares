include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

NPUINFO_OBJ = $(ARCH)/npuinfo.o
NPUINFO = $(TARGET_DIR)/drivers/$(HW)/npuinfo

$(NPUINFO): $(NPUINFO_OBJ) $(SDK_DIR)/lib/libbsp.a $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(NPUINFO_OBJ) -o $(NPUINFO) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(NPUINFO_OBJ) $(NPUINFO)
