include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

GPUCUBE_OBJS = $(ARCH)/gpucube.o
GPUCUBE = $(TARGET_DIR)/bin/gpucube

$(GPUCUBE): $(GPUCUBE_OBJS) $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(GPUCUBE_OBJS) -o $@ $(LDFLAGS) $(EWOK_LIB_X) $(EWOK_LIB_GRAPH) -lopenlibm $(BSP_LFLAGS) -lz $(EWOK_LIBC)

clean:
	rm -f $(GPUCUBE_OBJS) $(GPUCUBE)

.PHONY: clean
