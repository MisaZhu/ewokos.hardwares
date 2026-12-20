include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

# g2dclient / openlibm headers come from the source tree, not
# $(TARGET_DIR)/include: bsp is built in the basic_sys phase (via -C libs),
# which runs before $(SYS_ROOT_DIR)/basic installs openlibm's headers and
# before gui_sys installs libg2dclient's, so on a clean build the installed
# copies do not exist yet. g2d_arch.o (built here) includes <openlibm.h>
# under ARCH_BOOST, hence the openlibm source includes (src/ carries
# cdefs-compat.h, which openlibm's public headers pull in).
CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SYS_DIR)/platform/$(ARCH)/include/$(ARCH) \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SYS_DIR)/gui/libs/bt/include \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-I $(SYS_DIR)/basic/libs/openlibm/include \
	-I $(SYS_DIR)/basic/libs/openlibm/src \
	-Iinclude -I $(TARGET_DIR)/include

# bsp_g2d.c is the public g2d API only: the VideoCore back end it calls
# (vc_g2d/v3d_g2d and the generated QPU kernels) lives in libs/videocore and
# reaches the binaries through -lvideocore in BSP_LFLAGS.
#
# The gaussian-blur fallback calls arch_g2d_gaussian, which must be
# resolvable within libbsp (link order is -lgraph ... -lbsp, graph first
# and outside --start-group, so libgraph's g2d_arch.o is not pulled for a
# libbsp reference). Compile g2d_arch.c into a raspix-LOCAL object with
# this board's CFLAGS instead of reusing the shared flat
# platform/$(ARCH)/src/g2d_arch.o, which other HW targets also build and
# could leave stale under a different ARCH_VER/flags mix.
G2D_ARCH_OBJ = $(ARCH)/g2d_arch.o

LIB_BSP_OBJS = $(ARCH)/src/bsp_sd.o $(ARCH)/src/bsp_fb.o $(ARCH)/src/bsp_gpio.o $(ARCH)/src/bsp_spi.o \
	$(ARCH)/src/bsp_usb.o $(ARCH)/src/bsp_bt.o $(ARCH)/src/bsp_bootfs.o $(ARCH)/src/bsp_init.o $(ARCH)/src/bsp_nvme.o $(ARCH)/src/g2d/bsp_g2d.o $(G2D_ARCH_OBJ) $(ARCH)/src/g3d/bsp_g3d.o $(ARCH)/src/cl/bsp_cl.o

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS)
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)  $(BUILD_DIR)/lib/libarch_bcm283x.a
	cp -r include/* $(TARGET_DIR)/include

$(G2D_ARCH_OBJ): $(SYS_DIR)/platform/$(ARCH)/src/g2d_arch.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)
