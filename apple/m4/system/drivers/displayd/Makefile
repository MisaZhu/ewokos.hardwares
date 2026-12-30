# Shared displayd build for both SKUs.  Sources resolve SKU-first through
# VPATH: the SKU tree holds the board-divergent sources (displayd.c, dcp.c,
# atc_phy.c, adt_stub.c, smc.c, pmgr_stub.c, sio.c, dcp/dcp_audio.c - panel,
# ATC tuning, SMC keys and audio routing differ per board), the shared pool
# holds the common DCP/AFK/ASC plumbing plus the unified rtkit.c, m4_dart.c,
# dcp_iboot.c and dcp/dptx_phy.c (macbookpro superset/hardened versions,
# behaviour-identical on macmini).  The MacBook Pro links after libbsp
# (SMC server), hence the conditional prerequisite keyed on
# BSP_DISPLAYD_EXTRA.
include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include $(call m4inc,system/drivers/displayd) \
        $(call m4inc,system/drivers/displayd/dcp) \
        $(call m4inc,kernel/bsp) -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/displayd
VPATH = $(SKU_SYSTEM)/drivers/displayd:$(M4_SYSTEM)/drivers/displayd

SRCS = displayd.c m4_plat.c m4_dart.c adt_stub.c kboot_stub.c pmgr_stub.c \
	sart_stub.c asc.c rtkit.c smc.c afk.c dcp.c dcp_iboot.c iova.c \
	dcp/parser.c dcp/dpav_ep.c dcp/dcp_audio.c dcp/dptx_port_ep.c \
	dcp/dptx_phy.c dcp/system_ep.c atc_phy.c dpxbar.c sio.c
OBJS = $(patsubst %.c,$(OBJDIR)/%.o,$(SRCS))
TASK = $(TARGET_DIR)/drivers/$(HW)/displayd

BSP_DEP = $(if $(BSP_DISPLAYD_EXTRA),$(BUILD_DIR)/lib/libbsp.a)

$(TASK): $(OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libdisplayd.a $(BUILD_DIR)/lib/libgraph.a $(BSP_DEP)
	$(LD) -Ttext=100 $(OBJS) -o $(TASK) $(LDFLAGS) -ldisplayd $(EWOK_LIB_GRAPH) -ltinyjson $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(TASK)

.PHONY: clean