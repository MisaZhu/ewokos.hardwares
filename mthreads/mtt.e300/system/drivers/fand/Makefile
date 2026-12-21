include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

FAND_OBJS = $(ARCH)/fand.o
FAND = $(TARGET_DIR)/drivers/fand

$(FAND): $(FAND_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libbsp.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(FAND_OBJS) -o $@ $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(FAND_OBJS) $(FAND)

.PHONY: clean
