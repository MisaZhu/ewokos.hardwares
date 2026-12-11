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
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/platform/riscv/include/riscv \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-Iinclude -I $(TARGET_DIR)/include

# bsp_g2d.o is a thin dispatch layer onto the arch_g2d_* software back end;
# g2d_arch.o is bundled here too so its symbols resolve inside libbsp
# regardless of the -lgraph ... -lbsp link order.
LIB_BSP_OBJS = $(ARCH)/src/bsp_sd.o $(ARCH)/src/bsp_fb.o $(ARCH)/src/bsp_usb.o $(ARCH)/src/bsp_bt.o $(ARCH)/src/bsp_bootfs.o $(ARCH)/src/bsp_init.o $(ARCH)/src/bsp_nvme.o $(ARCH)/src/bsp_gpio.o $(ARCH)/src/bsp_g2d.o $(SYS_DIR)/platform/riscv/src/g2d_arch.o $(ARCH)/src/bsp_g3d.o $(ARCH)/src/bsp_cl.o

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS) \
		$(BUILD_DIR)/lib/libarch_virt.a
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)  $(BUILD_DIR)/lib/libarch_virt.a
	cp -r include/* $(TARGET_DIR)/include

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)

