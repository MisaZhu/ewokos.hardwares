# Shared powerd build for both SKUs.  powerd.c is SKU-private; the SMC
# server stack is compiled from the displayd sources through VPATH.  The
# MacBook Pro runs the SMC server here (-DSMC_SERVER, links libbsp); the
# mini knobs are empty (see skus/<sku>/make.inc).
include ../../../skus/sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += $(POWERD_CFLAGS) -I $(BUILD_DIR)/include \
        $(call m4inc,system/drivers/displayd) $(call m4inc,kernel/bsp) -std=gnu11 $(SKU_CFLAGS)

OBJDIR = $(SKU_OBJ_ROOT)/drivers/powerd
VPATH = $(SKU_SYSTEM)/drivers/powerd:$(SKU_SYSTEM)/drivers/displayd:$(M4_SYSTEM)/drivers/displayd

SMC_SRCS = smc asc rtkit m4_plat m4_dart adt_stub kboot_stub sart_stub iova
TASK_OBJS = $(OBJDIR)/powerd.o $(patsubst %,$(OBJDIR)/%.o,$(SMC_SRCS))
TASK = $(TARGET_DIR)/drivers/$(HW)/powerd

BSP_DEP = $(if $(filter -lbsp,$(POWERD_LDFLAGS)),$(BUILD_DIR)/lib/libbsp.a)

$(TASK): $(TASK_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BSP_DEP)
	$(LD) -Ttext=100 $(TASK_OBJS) -o $(TASK) $(LDFLAGS) $(POWERD_LDFLAGS) $(EWOK_LIBC)

$(OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TASK_OBJS) $(TASK)

.PHONY: clean