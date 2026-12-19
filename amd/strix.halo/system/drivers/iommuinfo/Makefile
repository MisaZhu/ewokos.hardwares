include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR = $(BUILD_DIR)/rootfs
LDFLAGS = -L $(BUILD_DIR)/lib
# Private board ABI headers must precede the staged SDK copy.
CFLAGS := -I ../../../include -I $(BUILD_DIR)/include $(CFLAGS)

IOMMUINFO_OBJ = $(ARCH)/iommuinfo.o $(ARCH)/acpi_parse.o $(ARCH)/acpi_tables.o $(ARCH)/iommu_probe.o
IOMMUINFO = $(TARGET_DIR)/drivers/$(HW)/iommuinfo

$(IOMMUINFO): $(IOMMUINFO_OBJ) $(SDK_DIR)/lib/libewoksys.a
	$(LD) -Ttext=100 $(IOMMUINFO_OBJ) -o $(IOMMUINFO) $(LDFLAGS) $(EWOK_LIBC)

$(ARCH)/acpi_parse.o: ../../../kernel/bsp/acpi_parse.c ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/acpi_tables.o: ../../../kernel/bsp/acpi_tables.c ../../../include/x86_acpi_tables.h ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/iommu_probe.o: ../../../kernel/bsp/iommu_probe.c ../../../include/x86_iommu.h ../../../include/x86_acpi_tables.h ../../../include/x86_acpi.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/iommuinfo.o: ../../../include/x86_iommu.h ../../../include/x86_platform.h ../../../include/x86_acpi.h

clean:
	rm -f $(IOMMUINFO_OBJ) $(IOMMUINFO_OBJ:.o=.d) $(IOMMUINFO)
