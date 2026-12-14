include ../../make.inc
SYS_DIR=$(ewokos)/system/
include $(SYS_DIR)/platform/riscv/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libs/libc/ewoksys/include \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SYS_DIR)/gui/libs/bt/include \
	-I ../../../include \
	-Iinclude -I $(TARGET_DIR)/include

LIB_BSP_OBJS = $(ARCH)/src/bsp_sd.o $(ARCH)/src/bsp_usb.o $(ARCH)/src/bsp_bt.o $(ARCH)/src/bsp_bootfs.o $(ARCH)/src/bsp_eth.o $(ARCH)/src/bsp_init.o $(ARCH)/src/bsp_nvme.o $(ARCH)/src/pcie.o $(ARCH)/src/nvme.o

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS) \
		$(BUILD_DIR)/lib/libarch_k3.a
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)  $(BUILD_DIR)/lib/libarch_k3.a
	cp -r include/* $(TARGET_DIR)/include
	cp ../../../include/k3_platform.h $(TARGET_DIR)/include/

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)

