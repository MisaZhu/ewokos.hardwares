# MacBook Pro multitouch trackpad daemon (SKU-private).  The MTP/SMC
# plumbing (smc/asc/rtkit/m4_plat/...) is shared with this SKU's displayd
# and powerd; headers resolve SKU-first through m4inc, objects land in
# build/obj/$(ARCH) like every other module.
include ../../../sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I$(SYS_DIR)/xwin/libs/x/include \
	$(call m4inc,system/drivers/displayd) $(call m4inc,kernel/bsp) \
	-std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/mtphid
VPATH = $(SKU_SYSTEM)/drivers/mtphid:$(SKU_SYSTEM)/drivers/displayd:$(M4_SYSTEM)/drivers/displayd

MTP_SRCS = smc asc rtkit m4_plat m4_dart adt_stub kboot_stub sart_stub iova
TASK_OBJS = $(OBJDIR)/mtphid.o $(addprefix $(OBJDIR)/,$(addsuffix .o,$(MTP_SRCS)))
TASK = $(TARGET_DIR)/drivers/$(HW)/mtphid

$(TASK): $(TASK_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libhid.a
	$(LD) -Ttext=100 $(TASK_OBJS) -o $(TASK) $(LDFLAGS) -lhid $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TASK_OBJS) $(TASK_OBJS:.o=.d) $(TASK)

.PHONY: clean