include ../system/make.inc
SYS_DIR = $(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../include

GUARD_OBJ = $(ARCH)/tco_guard.o
GUARD = $(TARGET_DIR)/bin/tco-guard

all: $(GUARD)

$(GUARD): $(GUARD_OBJ) $(SDK_DIR)/lib/libbsp.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(GUARD_OBJ) -o $@ $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(GUARD_OBJ) $(GUARD)

.PHONY: all clean
