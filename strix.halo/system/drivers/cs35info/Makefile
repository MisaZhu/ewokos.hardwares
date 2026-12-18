include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib

CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include -I $(SYS_DIR)/basic/libs/gpio/include

CS35OBJ = $(ARCH)/cs35info.o
CS35 = $(TARGET_DIR)/drivers/$(HW)/cs35info

$(CS35): $(CS35OBJ) $(SDK_DIR)/lib/libewoksys.a $(SDK_DIR)/lib/libbsp.a
	$(LD) -Ttext=100 $(CS35OBJ) -o $(CS35) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(CS35OBJ) $(CS35)
