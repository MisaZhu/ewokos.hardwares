/* Root-only immutable ACPI table diagnostics. No firmware mapping or hardware I/O. */
#include <x86_acpi_tables.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

_Static_assert(sizeof(x86_acpi_table_request_t) == 24, "ACPI table request ABI");

/* Quote firmware bytes, including embedded NULs, without terminal control codes. */
static void escaped(FILE *out, const uint8_t *bytes, size_t length) {
    fputc('"', out);
    for (size_t i = 0; i < length; ++i) {
        unsigned c = bytes[i];
        if (c == '\\' || c == '"')
            fprintf(out, "\\%c", (int)c);
        else if (c >= 0x20 && c <= 0x7e)
            fputc((int)c, out);
        else
            fprintf(out, "\\x%02x", c);
    }
    fputc('"', out);
}

static void print_id(uint64_t id) {
    uint8_t bytes[8];
    size_t length = sizeof(bytes);
    for (unsigned i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (uint8_t)(id >> (8u * i));
    while (length && bytes[length - 1] == 0)
        --length;
    escaped(stdout, bytes, length);
}

static const char *device_name(uint8_t type) {
    switch (type) {
    case 0: return "padding";
    case 1: return "all";
    case 2: return "select";
    case 3: return "range-start";
    case 4: return "range-end";
    case 0x40: return "extended-padding";
    case 0x42: return "alias-select";
    case 0x43: return "alias-range-start";
    case 0x46: return "extended-select";
    case 0x47: return "extended-range-start";
    case 0x48: return "special";
    case 0xf0: return "HID";
    default: return "unknown";
    }
}

static void print_device(const x86_ivrs_device_t *d) {
    printf("acpiinfo: device %s type=0x%02x devid=0x%04x flags=0x%02x length=%u%s",
            device_name(d->type), (unsigned)d->type, (unsigned)d->device_id,
            (unsigned)d->flags, d->length, d->known ? "" : " unsupported");
    if (d->type == 0x42 || d->type == 0x43 || d->type == 0x48)
        printf(" used-id=0x%04x (table value only)", (unsigned)d->used_id);
    if (d->type == 0x46 || d->type == 0x47)
        printf(" extended=0x%08x", d->extended);
    if (d->type == 0x48)
        printf(" handle=%u variety=%u", (unsigned)d->handle, (unsigned)d->variety);
    if (d->type == 0xf0) {
        printf(" HID=");
        print_id(d->hid);
        printf(" CID=");
        print_id(d->cid);
        printf(" uid-type=%u uid-length=%u", (unsigned)d->uid_type, d->uid_length);
        if (d->uid_type == 1 && d->uid_length)
            printf(" uid-first-byte=%u", (unsigned)d->uid[0]);
        printf(" uid=");
        escaped(stdout, d->uid, d->uid_length);
        printf(" uid-hex=");
        for (uint32_t i = 0; i < d->uid_length; ++i)
            printf("%02x", (unsigned)d->uid[i]);
    }
    putchar('\n');
}

static int inspect_ivrs(const uint8_t *data, uint32_t length) {
    int valid = x86_ivrs_validate(data, length);
    uint32_t cursor = 0, count = 0;
    if (valid != 0 && valid != -2) {
        fprintf(stderr, "acpiinfo: IVRS malformed typed structure; not usable hardware evidence\n");
        return 1;
    }
    if (valid == -2)
        fprintf(stderr, "acpiinfo: IVRS unsupported content; bounded diagnostics only, not a programmable IOMMU\n");
    for (uint32_t step = 0; step < length; ++step) {
        x86_ivrs_block_t b;
        uint32_t previous = cursor;
        int next = x86_ivrs_next_block(data, length, &cursor, &b);
        if (next == 1) {
            printf("acpiinfo: IVRS blocks=%u; table structure only, not IOMMU programmability\n", count);
            return valid == 0 ? 0 : 1;
        }
        if (next != 0 || cursor <= previous || cursor > length)
            break;
        ++count;
        if (b.type == 0x10 || b.type == 0x11 || b.type == 0x40) {
            printf("acpiinfo: IVHD type=0x%02x flags=0x%02x length=%u MMIO-base=0x%016llx PCI-segment=0x%04x devid=0x%04x cap-offset=0x%04x (table values; no MMIO read)\n",
                    (unsigned)b.type, (unsigned)b.flags, b.length,
                    (unsigned long long)b.base, (unsigned)b.segment,
                    (unsigned)b.device_id, (unsigned)b.capability_offset);
            printf("acpiinfo: IVHD info=0x%04x attributes=0x%08x efr=0x%016llx efr2=0x%016llx\n",
                    (unsigned)b.info, b.attributes, (unsigned long long)b.efr,
                    (unsigned long long)b.efr2);
            uint32_t device_cursor = 0;
            int ended = 0;
            for (uint32_t entry = 0; entry <= b.entries_length; ++entry) {
                x86_ivrs_device_t d;
                uint32_t prior = device_cursor;
                int item = x86_ivrs_next_device(&b, &device_cursor, &d);
                if (item == 1) {
                    ended = 1;
                    break;
                }
                if (item != 0 || device_cursor <= prior || device_cursor > b.entries_length)
                    break;
                print_device(&d);
            }
            if (!ended)
                break;
        } else if (b.type == 0x20 || b.type == 0x21 || b.type == 0x22) {
            printf("acpiinfo: IVMD type=0x%02x flags=0x%02x length=%u segment=0x%04x devid=0x%04x auxiliary=0x%04x range-start=0x%016llx range-length=0x%016llx (table values only)\n",
                    (unsigned)b.type, (unsigned)b.flags, b.length,
                    (unsigned)b.segment, (unsigned)b.device_id, (unsigned)b.auxiliary,
                    (unsigned long long)b.memory_start, (unsigned long long)b.memory_length);
        } else {
            printf("acpiinfo: unknown IVRS block type=0x%02x flags=0x%02x devid=0x%04x length=%u unsupported\n",
                    (unsigned)b.type, (unsigned)b.flags, (unsigned)b.device_id, b.length);
        }
    }
    fprintf(stderr, "acpiinfo: IVRS typed traversal invalid or exceeded bounds\n");
    return 1;
}

static int inspect_vfct(const uint8_t *data, uint32_t length) {
    uint32_t cursor = 0, count = 0;
    int result = 0;
    if (x86_vfct_validate(data, length) != 0) {
        fprintf(stderr, "acpiinfo: VFCT malformed typed structure; not usable hardware evidence\n");
        return 1;
    }
    for (uint32_t step = 0; step < length; ++step) {
        x86_vfct_image_t image;
        x86_atom_rom_t atom;
        uint32_t previous = cursor;
        int next = x86_vfct_next_image(data, length, &cursor, &image);
        if (next == 1) {
            if (count == 0)
                printf("acpiinfo: VFCT empty table: no VBIOS images; no acceleration evidence\n");
            else
                printf("acpiinfo: VFCT images=%u; no image selected or firmware loaded\n", count);
            return result;
        }
        if (next != 0 || cursor <= previous || cursor > length)
            break;
        if (image.length == 0) {
            printf("acpiinfo: VFCT empty record offset=%u; no VBIOS payload\n", image.offset);
            continue;
        }
        printf("acpiinfo: VFCT image=%u offset=%u bus=%u device=%u function=%u vendor=0x%04x product=0x%04x subvendor=0x%04x subsystem=0x%04x revision=0x%08x length=%u\n",
                count++, image.offset, image.bus, image.device, image.function,
                (unsigned)image.vendor, (unsigned)image.product,
                (unsigned)image.subvendor, (unsigned)image.subsystem,
                image.revision, image.length);
        if (x86_atom_rom_validate(image.data, image.length, &atom) != 0) {
            printf("acpiinfo: ATOM invalid (structure/signature); no GPU state inferred\n");
            result = 1;
        } else {
            printf("acpiinfo: ATOM structure/signature valid header-offset=%u header-size=%u format-revision=%u content-revision=%u; no GPU state inferred\n",
                    atom.header_offset, (unsigned)atom.header_size,
                    (unsigned)atom.format_revision, (unsigned)atom.content_revision);
        }
    }
    fprintf(stderr, "acpiinfo: VFCT typed traversal invalid or exceeded bounds\n");
    return 1;
}

static int save_raw(const char *path, const uint8_t *data, uint32_t length) {
    int fd = open(path, O_CREAT | O_EXCL | O_WRONLY, 0600);
    uint32_t written = 0;
    int result = 0;
    if (fd < 0) {
        fprintf(stderr, "acpiinfo: cannot create new output file ");
        escaped(stderr, (const uint8_t *)path, strlen(path));
        fprintf(stderr, " (errno=%d); existing files are never overwritten\n", errno);
        return 1;
    }
    /* At most one successful write per byte plus 64 interrupted attempts. */
    for (uint32_t attempt = 0; written < length && attempt < length + 64u; ++attempt) {
        ssize_t n = write(fd, data + written, length - written);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0 || (uint64_t)n > length - written) {
            result = 1;
            break;
        }
        written += (uint32_t)n;
    }
    if (written != length) {
        fprintf(stderr, "acpiinfo: raw export incomplete (%u/%u bytes); new file may be partial\n",
                written, length);
        result = 1;
    }
    /* Do not retry close: an interrupted close may already have released the fd. */
    if (close(fd) != 0) {
        fprintf(stderr, "acpiinfo: raw export close failed; new file may be incomplete\n");
        result = 1;
    }
    if (!result) {
        printf("acpiinfo: raw table saved to new file ");
        escaped(stdout, (const uint8_t *)path, strlen(path));
        printf(" (%u bytes); export is not typed-parse or hardware success\n", length);
    }
    return result;
}

int main(int argc, char **argv) {
    x86_acpi_table_request_t request = {0};
    const char *signature;
    uint8_t *data;
    uint32_t length, table;
    int result;
    if ((argc != 2 && argc != 3) ||
            (strcmp(argv[1], "IVRS") != 0 && strcmp(argv[1], "VFCT") != 0)) {
        fprintf(stderr, "usage: acpiinfo IVRS|VFCT [new-output-file]\n");
        return 1;
    }
    signature = argv[1];
    table = strcmp(signature, "IVRS") == 0 ? X86_ACPI_TABLE_IVRS : X86_ACPI_TABLE_VFCT;
    request.table = table;
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_ACPI_TABLE_READ,
                (ewokos_addr_t)&request, sizeof(request)) != 0) {
        fprintf(stderr, "acpiinfo: %s query unavailable (missing table or root permission required)\n", signature);
        return 1;
    }
    length = request.length;
    if (length < 36u || length > X86_ACPI_TABLE_MAX_BYTES || request.reserved != 0 ||
            request.table != table || request.capacity != 0 || request.data != 0) {
        fprintf(stderr, "acpiinfo: invalid ACPI query length/request\n");
        return 1;
    }
    data = malloc(length);
    if (!data) {
        fprintf(stderr, "acpiinfo: cannot allocate bounded ACPI table buffer\n");
        return 1;
    }
    request = (x86_acpi_table_request_t){0};
    request.table = table;
    request.capacity = length;
    request.data = (uint64_t)(uintptr_t)data;
    if (syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_ACPI_TABLE_READ,
                (ewokos_addr_t)&request, sizeof(request)) != 0) {
        fprintf(stderr, "acpiinfo: %s fetch failed\n", signature);
        free(data);
        return 1;
    }
    if (request.length != length || request.length > request.capacity ||
            request.reserved != 0 || request.table != table || request.capacity != length ||
            request.data != (uint64_t)(uintptr_t)data) {
        fprintf(stderr, "acpiinfo: invalid or changed immutable ACPI fetch length/request\n");
        free(data);
        return 1;
    }
    if (x86_acpi_table_validate(data, length, signature) != 0) {
        fprintf(stderr, "acpiinfo: %s invalid signature/length/checksum; no export\n", signature);
        free(data);
        return 1;
    }
    printf("acpiinfo: %s length=%u\n", signature, length);
    printf("acpiinfo: table-only diagnostic; no hardware initialization or readiness verified\n");
    result = table == X86_ACPI_TABLE_IVRS ? inspect_ivrs(data, length) : inspect_vfct(data, length);
    /* Generic validation permits explicit raw export even if typed parsing failed. */
    if (argc == 3 && save_raw(argv[2], data, length) != 0)
        result = 1;
    free(data);
    return result;
}
