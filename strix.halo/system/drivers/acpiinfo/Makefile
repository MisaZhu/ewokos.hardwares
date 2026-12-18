include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
# Private board ABI headers must precede the staged SDK copy.
CFLAGS := -I ../../../include -I ../../libs/bsp/include -I $(BUILD_DIR)/include $(CFLAGS)

ACPIINFO_OBJ = $(ARCH)/acpiinfo.o $(ARCH)/acpi_parse.o $(ARCH)/acpi_tables.o
ACPIINFO = $(TARGET_DIR)/drivers/$(HW)/acpiinfo

$(ACPIINFO): $(ACPIINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(ACPIINFO_OBJ) -o $(ACPIINFO) $(LDFLAGS) $(EWOK_LIBC)

$(ARCH)/acpi_parse.o: ../../../kernel/bsp/acpi_parse.c ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/acpi_tables.o: ../../../kernel/bsp/acpi_tables.c ../../../include/x86_acpi_tables.h ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/acpiinfo.o: ../../../include/x86_platform.h ../../../include/x86_acpi_tables.h ../../../include/x86_acpi.h

clean:
	rm -f $(ACPIINFO_OBJ) $(ACPIINFO_OBJ:.o=.d) $(ACPIINFO)
