include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include -I $(SYS_DIR)/gui/libs/usb/include -I $(SYS_DIR)/gui/libs/hid/include -Iinclude -I $(TARGET_DIR)/include

LIB_ARCH_BCM2712_OBJS = $(ARCH)/src/mailbox.o \
	$(ARCH)/src/pl011_uart.o \
	$(ARCH)/src/gpio.o \
	$(ARCH)/src/rp1.o \
	$(ARCH)/src/mmc.o \
	$(ARCH)/src/sdhci.o \
	$(ARCH)/src/framebuffer.o \
	$(ARCH)/src/native_hdmi.o \
	$(ARCH)/src/rp1_dpi.o \
	$(ARCH)/src/rp1_dsi.o \
	$(ARCH)/src/rp1_audio.o \
	$(ARCH)/src/hdmi_audio.o \
	$(ARCH)/src/i2c.o \
	$(ARCH)/src/spi.o \
	$(ARCH)/src/xhci.o \
	$(ARCH)/src/dwc2.o \
	$(ARCH)/src/nvme.o

ARCH_BCM2712 = $(TARGET_DIR)/lib/libarch_bcm2712.a

$(ARCH_BCM2712): $(LIB_ARCH_BCM2712_OBJS) $(TARGET_DIR)/include/bcm2712_platform.h
	$(AR) rs $(ARCH_BCM2712) $(LIB_ARCH_BCM2712_OBJS)
	cp -r include/* $(TARGET_DIR)/include

$(TARGET_DIR)/include/bcm2712_platform.h: ../../../include/bcm2712_platform.h
	@mkdir -p $(TARGET_DIR)/include
	@cp -p $< $@

clean:
	rm -f $(LIB_ARCH_BCM2712_OBJS)
	rm -f $(ARCH_BCM2712)
