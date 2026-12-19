include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs

LDFLAGS = -L $(BUILD_DIR)/lib
CFLAGS += -I $(BUILD_DIR)/include

SDHCID_OBJ = $(ARCH)/sdhcid.o
SDHCID_SRC = sdhcid.c
SDHCID = $(TARGET_DIR)/drivers/$(HW)/sdhcid

$(SDHCID): $(SDHCID_OBJ) \
		$(SDK_DIR)/lib/libewoksys.a \
		$(SDK_DIR)/lib/libext2.a \
		$(SDK_DIR)/lib/libext3.a \
		$(SDK_DIR)/lib/libsd.a \
		$(SDK_DIR)/lib/libbsp.a
	$(LD) -Ttext=100 $(SDHCID_OBJ) -o $(SDHCID) $(LDFLAGS) \
		$(BSP_LFLAGS) -lext2 -lext3 -lsd $(EWOK_LIBC)

$(SDHCID_OBJ): $(SDHCID_SRC)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(SDHCID_OBJ) $(SDHCID)