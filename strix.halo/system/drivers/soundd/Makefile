include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

SOUNDD_OBJ = $(ARCH)/soundd.o
SOUNDD = $(TARGET_DIR)/drivers/$(HW)/soundd
SOUNDTEST_OBJ = $(ARCH)/soundtest.o
SOUNDTEST = $(TARGET_DIR)/drivers/$(HW)/soundtest

all: $(SOUNDD) $(SOUNDTEST)

$(SOUNDD): $(SOUNDD_OBJ) $(SDK_DIR)/lib/libbsp.a $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(SOUNDD_OBJ) -o $(SOUNDD) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

$(SOUNDTEST): $(SOUNDTEST_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(SOUNDTEST_OBJ) -o $(SOUNDTEST) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(SOUNDD_OBJ) $(SOUNDD) $(SOUNDTEST_OBJ) $(SOUNDTEST)
