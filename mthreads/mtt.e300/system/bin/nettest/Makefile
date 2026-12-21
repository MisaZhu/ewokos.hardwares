include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

NETTEST_OBJS = $(ARCH)/nettest.o
NETTEST = $(TARGET_DIR)/bin/nettest

$(NETTEST): $(NETTEST_OBJS) $(BUILD_DIR)/lib/libsocket.a $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(NETTEST_OBJS) -o $@ $(LDFLAGS) -lsocket $(EWOK_LIBC)

clean:
	rm -f $(NETTEST_OBJS)

.PHONY: clean
