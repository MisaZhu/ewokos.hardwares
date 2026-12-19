include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

MT7925INFO_OBJ = $(ARCH)/mt7925info.o
MT7925INFO = $(TARGET_DIR)/drivers/$(HW)/mt7925info

$(MT7925INFO): $(MT7925INFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(MT7925INFO_OBJ) -o $(MT7925INFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(MT7925INFO_OBJ) $(MT7925INFO)
