include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
# Private board ABI headers must precede the staged SDK copy.
CFLAGS := -I ../../../include -I ../../libs/bsp/include -I $(BUILD_DIR)/include $(CFLAGS)

PCIINFO_OBJ = $(ARCH)/pciinfo.o $(ARCH)/acpi_parse.o
PCIINFO = $(TARGET_DIR)/drivers/$(HW)/pciinfo

$(PCIINFO): $(PCIINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(PCIINFO_OBJ) -o $(PCIINFO) $(LDFLAGS) $(EWOK_LIBC)

$(ARCH)/acpi_parse.o: ../../../kernel/bsp/acpi_parse.c ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(PCIINFO_OBJ) $(PCIINFO_OBJ:.o=.d) $(PCIINFO)
