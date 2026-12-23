include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SYS_DIR)/platform/$(ARCH)/include/$(ARCH) \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-I $(SYS_DIR)/basic/libs/openlibm/include \
	-I $(SYS_DIR)/basic/libs/openlibm/src \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(MAKEINC_DIR)/../include \
	-I include -I $(TARGET_DIR)/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/basic/libs/zlib -std=gnu11

LIB_BSP_OBJS = $(ARCH)/src/bsp_init.o \
	$(ARCH)/src/bsp_bootfs.o \
	$(ARCH)/src/bsp_sd.o \
	$(ARCH)/src/bsp_nvme.o \
	$(ARCH)/src/bsp_gpu.o \
	$(ARCH)/src/bsp_disp.o \
	$(ARCH)/src/bsp_g2d.o \
	$(SYS_DIR)/platform/$(ARCH)/src/g2d_arch.o \
	$(ARCH)/src/bsp_g3d.o \
	$(ARCH)/src/bsp_cl.o \
	$(ARCH)/src/bsp_gpio.o \
	$(ARCH)/src/bsp_i2c.o \
	$(ARCH)/src/bsp_pca9555.o \
	$(ARCH)/src/bsp_qspi.o \
	$(ARCH)/src/bsp_eth.o \
	$(ARCH)/src/bsp_fan.o \
	$(ARCH)/src/bsp_usb.o \
	$(ARCH)/src/xhci.o \
	$(ARCH)/src/e300_emmc.o

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS)
	@mkdir -p $(TARGET_DIR)/lib
	@mkdir -p $(TARGET_DIR)/include
	cp -r include/* $(TARGET_DIR)/include/
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)

.PHONY: clean
