include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

OBJS = $(ARCH)/reboot.o
TARGET = $(TARGET_DIR)/bin/reboot

all: $(TARGET)

# system/basic stages a generic SYS_PLATFORM_CTL reboot into this same rootfs
# slot earlier in every phase; its relink refreshes the target mtime, which
# would make this rule look up to date and leave the generic binary in place
# (BCM2712 has no PSCI reset, so that binary can never reset this board).
# Always relink so the powerd client wins the slot.
$(TARGET): $(OBJS) $(BUILD_DIR)/lib/libewoksys.a FORCE
	$(LD) -Ttext=100 $(OBJS) -o $(TARGET) $(LDFLAGS) $(EWOK_LIBC)

FORCE:

clean:
	rm -f $(OBJS) $(TARGET)
