include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib

CFLAGS += -I $(BUILD_DIR)/include

PMU_OBJS = $(ARCH)/powerd.o
PMU = $(TARGET_DIR)/drivers/$(HW)/powerd
POWERINFO_OBJ = $(ARCH)/powerinfo.o
POWERINFO = $(TARGET_DIR)/drivers/$(HW)/powerinfo

all: $(PMU) $(POWERINFO)

$(PMU): $(PMU_OBJS) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(PMU_OBJS) -o $(PMU) $(LDFLAGS) $(EWOK_LIBC)

$(POWERINFO): $(POWERINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(POWERINFO_OBJ) -o $(POWERINFO) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(PMU_OBJS) $(PMU) $(POWERINFO_OBJ) $(POWERINFO)
