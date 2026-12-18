include ../../make.inc
SYS_DIR=$(ewokos)/system/
include $(SYS_DIR)/platform/arm/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

# bsp_g2d.c is the pure-software dispatch layer (copied from the ev3/virt
# lineage): it forwards every bsp_g2d_* op to the arch_g2d_* back end. It
# needs g2d_arch.h (platform/$(ARCH)/include) and g2dclient.h (gui/libs)
# from the source tree, because bsp is built in the libs phase before gui
# installs the g2dclient headers.
#
# arch_g2d_* must be resolvable within libbsp (link order is -lgraph ...
# -lbsp, graph first and outside --start-group). Compile g2d_arch.c into
# an orangepi-LOCAL object with this board's CFLAGS instead of reusing the
# shared flat platform/$(ARCH)/src/g2d_arch.o, which other HW targets also
# build and could leave stale under a different ARCH_VER/flags mix.
CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SYS_DIR)/platform/$(ARCH)/include/$(ARCH) \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/gui/libs/graph/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SYS_DIR)/gui/libs/bt/include \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-Iinclude -I $(TARGET_DIR)/include

ifeq ($(G_2D_BOOST),yes)
CFLAGS += -mfpu=neon-vfpv4 -DGRAPH_2D_BOOST
CXXFLAGS += -mfpu=neon-vfpv4 -DGRAPH_2D_BOOST
endif

G2D_ARCH_OBJ = $(ARCH)/g2d_arch.o

LIB_BSP_OBJS = $(ARCH)/src/bsp_sd.o $(ARCH)/src/bsp_fb.o $(ARCH)/src/bsp_gpio.o $(ARCH)/src/bsp_usb.o $(ARCH)/src/bsp_bt.o $(ARCH)/src/bsp_bootfs.o $(ARCH)/src/bsp_init.o $(ARCH)/src/bsp_nvme.o \
	$(ARCH)/src/bsp_g2d.o $(G2D_ARCH_OBJ) $(ARCH)/src/bsp_g3d.o $(ARCH)/src/bsp_cl.o

BSP = $(TARGET_DIR)/lib/libbsp.a 

$(BSP): $(LIB_BSP_OBJS) \
		$(BUILD_DIR)/lib/libarch_orangepi.a
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)  $(BUILD_DIR)/lib/libarch_orangepi.a
	cp -r include/* $(TARGET_DIR)/include

$(G2D_ARCH_OBJ): $(SYS_DIR)/platform/$(ARCH)/src/g2d_arch.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)

