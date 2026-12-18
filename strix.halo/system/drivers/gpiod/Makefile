include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../libs/bsp/include -I ../../../include -I $(SYS_DIR)/basic/libs/gpio/include

GPIOD_OBJ = $(ARCH)/gpiod.o
GPIOD = $(TARGET_DIR)/drivers/$(HW)/gpiod
GPIOTEST_OBJ = $(ARCH)/gpiotest.o
GPIOTEST = $(TARGET_DIR)/drivers/$(HW)/gpiotest

all: $(GPIOD) $(GPIOTEST)

$(GPIOD): $(GPIOD_OBJ) $(SDK_DIR)/lib/libewoksys.a $(SDK_DIR)/lib/libbsp.a
	$(LD) -Ttext=100 $(GPIOD_OBJ) -o $(GPIOD) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

$(GPIOTEST): $(GPIOTEST_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(GPIOTEST_OBJ) -o $(GPIOTEST) $(LDFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(GPIOD_OBJ) $(GPIOD) $(GPIOTEST_OBJ) $(GPIOTEST)
