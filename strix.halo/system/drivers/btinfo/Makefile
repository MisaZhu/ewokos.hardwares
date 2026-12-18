include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

BTINFO_OBJ = $(ARCH)/btinfo.o
BTINFO = $(TARGET_DIR)/drivers/$(HW)/btinfo
BTCTL_OBJ = $(ARCH)/btctl.o
BTCTL = $(TARGET_DIR)/drivers/$(HW)/btctl

all: $(BTINFO) $(BTCTL)

$(BTINFO): $(BTINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(BTINFO_OBJ) -o $(BTINFO) $(LDFLAGS) $(EWOK_LIBC)

$(BTCTL): $(BTCTL_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(BTCTL_OBJ) -o $(BTCTL) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(BTINFO_OBJ) $(BTINFO) $(BTCTL_OBJ) $(BTCTL)
