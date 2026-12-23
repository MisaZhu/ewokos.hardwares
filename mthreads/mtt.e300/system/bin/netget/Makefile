include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

NETGET_OBJS = $(ARCH)/netget.o
NETGET = $(TARGET_DIR)/bin/netget

$(NETGET): $(NETGET_OBJS) $(BUILD_DIR)/lib/libewoksys.a $(BUILD_DIR)/lib/libsocket.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(NETGET_OBJS) -o $@ $(LDFLAGS) -lsocket $(EWOK_LIBC)

clean:
	rm -f $(NETGET_OBJS) $(NETGET)

.PHONY: clean
