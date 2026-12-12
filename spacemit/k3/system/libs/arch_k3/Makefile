include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libs/libc/ewoksys/include -Iinclude -I $(TARGET_DIR)/include

LIB_ARCH_K3_OBJS = $(ARCH)/src/sd.o

ARCH_K3 = $(TARGET_DIR)/lib/libarch_k3.a

$(ARCH_K3): $(LIB_ARCH_K3_OBJS)
	$(AR) rcs $(ARCH_K3) $(LIB_ARCH_K3_OBJS)
	cp -r include/* $(TARGET_DIR)/include

clean:
	rm -f $(LIB_ARCH_K3_OBJS)
	rm -f $(ARCH_K3)


