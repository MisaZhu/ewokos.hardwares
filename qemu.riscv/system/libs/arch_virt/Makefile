include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)

LDFLAGS = -L $(TARGET_DIR)/lib

CFLAGS += -I $(SYS_DIR)/basic/libs/libc/ewoksys/include -Iinclude -I $(TARGET_DIR)/include

LIB_ARCH_VIRT_OBJS = $(ARCH)/src/sd.o $(ARCH)/src/dma.o $(ARCH)/src/fw_cfg.o $(ARCH)/src/framebuffer.o $(ARCH)/src/virtio.o

ARCH_VIRT = $(TARGET_DIR)/lib/libarch_virt.a

$(ARCH_VIRT): $(LIB_ARCH_VIRT_OBJS)
	$(AR) rcs $(ARCH_VIRT) $(LIB_ARCH_VIRT_OBJS)
	cp -r include/* $(TARGET_DIR)/include

clean:
	rm -f $(LIB_ARCH_VIRT_OBJS)
	rm -f $(ARCH_VIRT)


