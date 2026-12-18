include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib

CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include

DMICD_OBJ = $(ARCH)/dmicd.o
DMICD = $(TARGET_DIR)/drivers/$(HW)/dmicd
DMICTEST_OBJ = $(ARCH)/dmictest.o
DMICTEST = $(TARGET_DIR)/drivers/$(HW)/dmictest

all: $(DMICD) $(DMICTEST)

$(DMICD): $(DMICD_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(DMICD_OBJ) -o $(DMICD) $(LDFLAGS) $(EWOK_LIBC)

$(DMICTEST): $(DMICTEST_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(DMICTEST_OBJ) -o $(DMICTEST) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(DMICD_OBJ) $(DMICD) $(DMICTEST_OBJ) $(DMICTEST)
