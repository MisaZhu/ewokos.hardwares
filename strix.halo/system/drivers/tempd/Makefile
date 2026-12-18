include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib

CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

TEMPD_OBJ = $(ARCH)/tempd.o
TEMPD = $(TARGET_DIR)/drivers/$(HW)/tempd

$(TEMPD): $(TEMPD_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(TEMPD_OBJ) -o $(TEMPD) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(TEMPD_OBJ) $(TEMPD)
