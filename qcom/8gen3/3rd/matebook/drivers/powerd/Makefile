# gaokun3 (MateBook E Go) Huawei EC battery + power daemon; see README.md.
include ../../../../system/make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = ../../build

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include -I ../../../../include

SRCS = powerd.c gaokun_power.c gaokun_ec.c gaokun_ec_hw.c gaokun_i2c.c
OBJS = $(addprefix $(ARCH)/,$(SRCS:.c=.o))
TARGET = $(TARGET_DIR)/drivers/matebook/powerd

$(TARGET): $(OBJS) $(BUILD_DIR)/lib/libewoksys.a
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(OBJS) -o $(TARGET) $(LDFLAGS) $(EWOK_LIBC)

$(ARCH)/%.o: %.c
	@mkdir -p $(ARCH)
	$(CC) $(CFLAGS) -c $< -o $@

test:
	sh tests/run.sh

clean:
	rm -f $(OBJS) $(ARCH)/*.d $(TARGET)

.PHONY: all test clean
