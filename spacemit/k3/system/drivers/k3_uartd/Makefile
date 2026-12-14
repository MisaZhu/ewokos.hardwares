include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

K3_UARTD_OBJS = $(ARCH)/k3_uartd.o
K3_UARTD = $(TARGET_DIR)/drivers/k3/k3_uartd

$(K3_UARTD): $(K3_UARTD_OBJS) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(K3_UARTD_OBJS) -o $(K3_UARTD) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(K3_UARTD_OBJS) $(K3_UARTD)
