include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib

CFLAGS += -I $(BUILD_DIR)/include

VGACOND_OBJS = $(ARCH)/vgacond.o

VGACOND = $(TARGET_DIR)/drivers/$(HW)/vgacond

$(VGACOND): $(VGACOND_OBJS) \
		$(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(VGACOND_OBJS) -o $(VGACOND) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(VGACOND_OBJS) $(VGACOND)
