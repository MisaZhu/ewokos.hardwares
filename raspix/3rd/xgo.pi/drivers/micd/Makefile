TASK_OBJS = micd.o wm8960_shared.o
TASK = micd

include ../../../make.inc

MF_ROOT_DIR=../..
BUILD_DIR = $(MF_ROOT_DIR)/build/drivers/$(MF)

all: $(TASK)

micd.o: micd.c
	$(CC) $(CFLAGS) -c $< -o $@

wm8960_shared.o: ../soundd/wm8960.c ../soundd/wm8960.h
	$(CC) $(CFLAGS) -c ../soundd/wm8960.c -o $@

# Flat objects live outside $(ARCH)/, so make.rule's DEP_FILES find never
# picks their .d sidecars up: include them here or header changes go unnoticed.
-include $(TASK_OBJS:.o=.d)

$(TASK): $(TASK_OBJS) \
		$(SDK_DIR)/lib/libewoksys.a \
		$(SDK_DIR)/lib/libarch_bcm283x.a \
		$(SDK_DIR)/lib/libbsp.a
	mkdir -p $(BUILD_DIR)
	$(LD) -Ttext=100 $(TASK_OBJS) -o $(BUILD_DIR)/$(TASK) $(LDFLAGS) $(BSP_LFLAGS) $(EWOK_LIBC)

clean:
	rm -f $(TASK_OBJS)
