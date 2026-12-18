include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

PMCINFO_OBJ = $(ARCH)/pmcinfo.o
PMCINFO = $(TARGET_DIR)/drivers/$(HW)/pmcinfo

$(PMCINFO): $(PMCINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(PMCINFO_OBJ) -o $(PMCINFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(PMCINFO_OBJ) $(PMCINFO)
