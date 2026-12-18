include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

# g2dclient / openlibm headers come from the source tree, not
# $(TARGET_DIR)/include: bsp is built in the basic_sys phase, before
# $(SYS_ROOT_DIR)/basic installs openlibm's headers and before gui_sys
# installs libg2dclient's headers, so on a clean build the installed copies
# do not exist yet. g2d_arch.o (built here) includes <openlibm.h> under
# ARCH_BOOST, hence the openlibm source include.
CFLAGS += -I $(MAKEINC_DIR)/../include \
	-I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SYS_DIR)/platform/$(ARCH)/include/$(ARCH) \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/gui/libs/graph/include \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SYS_DIR)/gui/libs/bt/include \
	-I $(SYS_DIR)/basic/libs/openlibm/include \
	-I $(SYS_DIR)/basic/libs/openlibm/src \
	-Iinclude -I $(TARGET_DIR)/include

# bsp_g2d.o is a thin dispatch layer onto the arch_g2d_* software back end;
# g2d_arch.o is bundled here too so its symbols resolve inside libbsp
# regardless of the -lgraph ... -lbsp link order.
LIB_BSP_OBJS = $(ARCH)/src/bsp_sd.o $(ARCH)/src/bsp_fb.o $(ARCH)/src/bsp_gpio.o $(ARCH)/src/bsp_usb.o $(ARCH)/src/bsp_usbbt.o $(ARCH)/src/bsp_bt.o $(ARCH)/src/bsp_bootfs.o $(ARCH)/src/bsp_init.o $(ARCH)/src/uhci.o $(ARCH)/src/xhci.o \
	$(ARCH)/src/nvme.o $(ARCH)/src/ahci.o $(ARCH)/src/bsp_eth.o $(ARCH)/src/bsp_r8125.o $(ARCH)/src/bsp_aqc113.o $(ARCH)/src/bsp_sdhci.o $(ARCH)/src/bsp_rtsx.o $(ARCH)/src/bsp_btmtk.o \
	$(ARCH)/src/bsp_g2d.o $(SYS_DIR)/platform/$(ARCH)/src/g2d_arch.o $(ARCH)/src/bsp_g3d.o $(ARCH)/src/bsp_cl.o $(ARCH)/src/bsp_amdgpu.o $(ARCH)/src/bsp_amdgpu_gpu.o $(ARCH)/src/amdgpu_discovery.o $(ARCH)/src/bsp_amdxdna.o $(ARCH)/src/amdxdna_mailbox.o $(ARCH)/src/bsp_cs35l41.o

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS)
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS)
	cp -r include/* $(TARGET_DIR)/include

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)
