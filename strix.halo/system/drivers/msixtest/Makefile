include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
# Public board ABI before staged SDK; PCI wrappers are inline, no -lbsp.
CFLAGS := -I ../../../include -I ../../libs/bsp/include -I $(BUILD_DIR)/include $(CFLAGS)

MSIXTEST_OBJ = $(ARCH)/msixtest.o
MSIXTEST = $(TARGET_DIR)/drivers/$(HW)/msixtest

$(MSIXTEST): $(MSIXTEST_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(MSIXTEST_OBJ) -o $(MSIXTEST) $(LDFLAGS) $(EWOK_LIBC)

$(ARCH)/msixtest.o: ../../../include/x86_msix.h ../../libs/bsp/include/bsp/x86_pio.h

clean:
	rm -f $(MSIXTEST_OBJ) $(MSIXTEST_OBJ:.o=.d) $(MSIXTEST)
