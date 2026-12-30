# Shared libbsp build for both SKUs.  Most backends are SKU-private (board
# wiring differs); the common DART/PCIe/eth/ANE plumbing lives in the shared
# pool and resolves through VPATH.  SKU differences are knobs from make.inc:
#   BSP_SKU_OBJS       - SKU-only backends (mini: bsp_m4_kllm; mbp: sdhci+smc)
#   BSP_DISPLAYD_EXTRA - extra displayd-derived objects (mbp: smc)
include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I $(SYS_DIR)/basic/libs/sd/include \
	-I $(SYS_DIR)/basic/libs/gpio/include \
	-I $(SYS_DIR)/gui/libs/usb/include \
	-I $(SYS_DIR)/gui/libs/hid/include \
	-I $(SKU_INC_DIR) \
	$(call m4inc,system/drivers/displayd) \
	$(call m4inc,system/drivers/displayd/dcp) \
	-I $(SYS_DIR)/gui/libs/g2dclient/include \
	-I $(SYS_DIR)/gui/libs/bt/include \
	$(call m4inc,system/libs/agx/include) \
	$(call m4inc,system/libs/bsp/include) \
	$(call m4inc,system/libs/bsp/src) \
	-I $(TARGET_DIR)/include -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/libs/bsp
VPATH = $(SKU_SYSTEM)/libs/bsp:$(M4_SYSTEM)/libs/bsp:$(SKU_SYSTEM)/drivers/displayd:$(M4_SYSTEM)/drivers/displayd

# displayd-derived objects (m4_plat/m4_dart/adt_stub/... resolve through
# VPATH into the displayd dirs; parser comes from displayd/dcp).
DISPLAYD_SRCS = m4_plat m4_dart adt_stub kboot_stub iova asc rtkit afk $(BSP_DISPLAYD_EXTRA)

LIB_BSP_OBJS = $(addprefix $(OBJDIR)/src/, \
	bsp_init.o \
	bsp_bootfs.o \
	bsp_sd.o \
	bsp_nvme.o \
	bsp_gpio.o \
	bsp_dart_pt.o \
	bsp_dart_hw.o \
	bsp_m4_dart_shared.o \
	bsp_pci.o \
	bsp_eth.o \
	bsp_eth_virtio.o \
	xhci.o \
	dwc3.o \
	bsp_usb.o \
	bsp_usbbt_stub.o \
	bsp_bt.o \
	bsp_sart.o \
	bsp_m4_rtkit_support.o \
	$(patsubst %,%.o,$(DISPLAYD_SRCS)) \
	parser.o \
	bsp_g2d.o \
	bsp_g3d.o \
	bsp_ane.o \
	bsp_cl.o \
	bsp_i2c.o \
	bsp_cs42l84.o \
	bsp_tas2764.o \
	bsp_spmi.o \
	bsp_usbpd.o \
	bsp_aop.o \
	bsp_admac.o \
	bsp_usbc.o \
	bsp_acio.o) \
	$(addprefix $(OBJDIR)/,$(BSP_SKU_OBJS))

BSP = $(TARGET_DIR)/lib/libbsp.a

$(BSP): $(LIB_BSP_OBJS) $(BUILD_DIR)/lib/libagx.a
	@mkdir -p $(TARGET_DIR)/lib
	$(AR) rcs $(BSP) $(LIB_BSP_OBJS) $(BUILD_DIR)/lib/libagx.a
	mkdir -p $(TARGET_DIR)/include
	@for d in $(M4_SYSTEM)/libs/bsp/include $(SKU_SYSTEM)/libs/bsp/include; do \
		if [ -d $$d ]; then cp -r $$d/* $(TARGET_DIR)/include/; fi; \
	done

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# displayd-derived objects: the source sits flat in the displayd dirs, not
# under bsp/src, so map them explicitly (VPATH resolves SKU-first).
DISPLAYD_OBJS = $(addprefix $(OBJDIR)/src/,$(patsubst %,%.o,$(DISPLAYD_SRCS)))
$(DISPLAYD_OBJS): $(OBJDIR)/src/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR)/src/parser.o: dcp/parser.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(LIB_BSP_OBJS)
	rm -f $(BSP)

.PHONY: clean