/*
 * Apple M4 family UEFI boot loader (EFI/BOOT/BOOTAA64.EFI), shared by the
 * Mac mini (Mac16,10 / J773g) and MacBook Pro (Mac16,1 / J604AP) SKUs.
 * APPLE_M4_MACBOOKPRO selects the board-specific bits.
 *
 * Boot is permanently EwokOS.  On the Mac mini an optional request marker
 * (\EFI\EWOKOS\request) selects a boot target before the marker is consumed
 * and rewritten to "cleared\n":
 *   - "ewokos\n" -> boot EwokOS;
 *   - "linux\n"  -> chainload the original GRUB (\EFI\BOOT\grubaa64.efi)
 *                    for the maintenance environment;
 *   - absent/other -> boot EwokOS.
 * The MacBook Pro consults no ESP marker or boot selection.
 *
 * On the EwokOS path:
 *   - load KERNEL.BIN and INITRAMFS.IMG from the ESP (\EFI\EWOKOS\);
 *   - collect GOP framebuffer, UEFI memory map, device tree model and
 *     runtime services pointers into the bootinfo page;
 *   - ExitBootServices, then in jump_no_mmu disable MMU/caches and jump to
 *     the kernel .init entry. On the Mac mini the boot chain's WD1 guard
 *     (60s) is left armed and powerd pings it; the loader itself only
 *     programs WD1 for explicit fatal resets. On the MacBook Pro the
 *     loader arms WD1 (77s kernel guard) with physical addresses. WD1 is
 *     never touched while UEFI MMU page tables are active.
 *
 * On any fatal EwokOS error it forces a hardware reset so the next boot
 * returns to the default EwokOS path.
 */
#include "efi.h"
#include "../include/apple_m4_platform.h"
#include "../kernel/bsp/fb_font.h"

#ifdef APPLE_M4_QEMU_TEST
_Static_assert(APPLE_M4_KERNEL_PHYS == 0x48080000ULL,
        "QEMU kernel load address drift");
#else
_Static_assert(APPLE_M4_KERNEL_PHYS == 0x10011384000ULL,
        "M4 kernel load address must match kernel/config.mk LOAD_ADDRESS");
#endif

#define WDT_BASE            0x3882b0000ULL
#ifdef APPLE_M4_MACBOOKPRO
#define WDT_REF_HZ          24000000ULL
#define WDT_KERNEL_S        77
#endif

#define KERNEL_CORE_LEN     (0x2000000ULL) /* 32MB core + pools estimate */
#define KERNEL_MAX_SIZE     (16ULL * 1024 * 1024)
#define RAMDISK_DIR         "\\EFI\\EWOKOS\\"
#define KERNEL_NAME         "\\EFI\\EWOKOS\\KERNEL.BIN"
#define INITRAMFS_NAME      "\\EFI\\EWOKOS\\INITRAMFS.IMG"

/* ---- basic libc ------------------------------------------------------- */

void* memcpy(void* d, const void* s, uint64_t n) {
    uint8_t* p = (uint8_t*)d;
    const uint8_t* q = (const uint8_t*)s;
    while (n--) *p++ = *q++;
    return d;
}

void* memset(void* d, int c, uint64_t n) {
    uint8_t* p = (uint8_t*)d;
    while (n--) *p++ = (uint8_t)c;
    return d;
}

static uint64_t slen(const char* s) {
    uint64_t n = 0;
    while (s[n]) n++;
    return n;
}

static void ascii_to_w(const char* s, CHAR16* out, uint64_t cap) {
    uint64_t i = 0;
    for (; s[i] && i + 1 < cap; i++)
        out[i] = (CHAR16)(uint8_t)s[i];
    out[i] = 0;
}

/* ---- console ---------------------------------------------------------- */

static EFI_SYSTEM_TABLE* gST;
static EFI_BOOT_SERVICES* gBS;
static EFI_HANDLE gImage;
static EFI_LOADED_IMAGE_PROTOCOL* gImageInfo;

static void con_puts(const char* s) {
#ifdef APPLE_M4_QEMU_TEST
    CHAR16 buf[130];
    uint32_t n = 0;
    if (gST == 0 || gST->ConOut == 0 || gST->ConOut->OutputString == 0)
        return;
    while (*s) {
        char c = *s++;
        if (c == '\n') {
            buf[n++] = '\r';
            buf[n] = 0;
            gST->ConOut->OutputString(gST->ConOut, buf);
            n = 0;
            buf[n++] = '\n';
        } else {
            buf[n++] = (CHAR16)(uint8_t)c;
        }
        if (n >= 120) {
            buf[n] = 0;
            gST->ConOut->OutputString(gST->ConOut, buf);
            n = 0;
        }
    }
    if (n) {
        buf[n] = 0;
        gST->ConOut->OutputString(gST->ConOut, buf);
    }
#else
    (void)s;
#endif
}

static void con_hex(uint64_t v) {
    char b[19];
    static const char h[] = "0123456789abcdef";
    int i;
    b[0] = '0'; b[1] = 'x';
    for (i = 0; i < 16; i++)
        b[2 + i] = h[(v >> (60 - 4 * i)) & 0xf];
    b[18] = 0;
    con_puts(b);
}

static void con_dec(uint64_t v) {
    char b[24];
    int i = 23;
    b[i] = 0;
    if (v == 0) b[--i] = '0';
    while (v && i > 0) {
        b[--i] = (char)('0' + (v % 10));
        v /= 10;
    }
    con_puts(&b[i]);
}

/* ---- watchdog / reset guard ------------------------------------------ */
/*
 * WD1 writes are only safe once our own MMU is off (U-Boot's UEFI page tables
 * do not have to map SoC MMIO such as 0x3882b0000). no_mmu_force_reset()
 * therefore programs WD1 with physical addresses after clearing SCTLR.M;
 * on the MacBook Pro jump_no_mmu() arms the kernel guard the same way.
 * On the Mac mini the boot chain's WD1 guard stays armed; powerd keeps it
 * suppressed.
 */

typedef struct {
    void* Hdr[3];
    void* GetTime;
    void* SetTime;
    void* GetWakeupTime;
    void* SetWakeupTime;
    void* SetVirtualAddressMap;
    void* ConvertPointer;
    void* GetVariable;
    void* GetNextVariableName;
    uint64_t (*SetVariable)(void* Name, EFI_GUID* Guid, uint32_t Attr,
                            uint64_t Size, void* Data);
    void* GetNextHighMonotonicCount;
    void (*ResetSystem)(uint32_t Type, EFI_STATUS Status, UINTN Size, void* Data);
} EFI_RUNTIME_SERVICES_MIN;

#ifndef APPLE_M4_QEMU_TEST
static void __attribute__((noreturn)) no_mmu_force_reset(void) {
    register uint64_t wdt __asm__("x2") = WDT_BASE;
    __asm__ volatile(
        "msr daifset, #0xf\n"
        "mrs x0, sctlr_el1\n"
        "bic x0, x0, #1\n"
        "bic x0, x0, #(1 << 2)\n"
        "bic x0, x0, #(1 << 12)\n"
        "msr sctlr_el1, x0\n"
        "isb\n"
        "dsb sy\n"
        /* Decisive reset: non-zero BITE (2s) then RESET_EN, matching the
         * powerd reboot sequence (CTRL-first with BITE=0 can leave
         * WD1 idle and wedge the CPU in wfi). */
        "str wzr, [x2, #0x10]\n"
        "mov w0, #0x6c00\n"
        "movk w0, #0x2dc, lsl #16\n"
        "str w0, [x2, #0x14]\n"
        "dsb sy\n"
        "mov w0, #4\n"
        "str w0, [x2, #0x1c]\n"
        "dsb sy\n"
        "1: wfi\n"
        "b 1b\n"
        :: "r"(wdt) : "x0", "memory");
    for (;;) __asm__ volatile("wfi");
}
#endif

static void __attribute__((noreturn)) fatal_reset(const char* msg) {
    con_puts("[am4] FATAL: ");
    con_puts(msg);
    con_puts("\n");
    EFI_RUNTIME_SERVICES_MIN* rt =
        (EFI_RUNTIME_SERVICES_MIN*)gST->RuntimeServices;
    if (rt && rt->ResetSystem)
        rt->ResetSystem(0, 0, 0, 0);
#ifndef APPLE_M4_QEMU_TEST
    no_mmu_force_reset();
#else
    for (;;) __asm__ volatile("wfi");
#endif
}

/* ---- memory allocation helpers --------------------------------------- */
static void cache_clean(void* start, uint64_t size);
static int get_memory_map(void);

/* ---- memory allocation helpers --------------------------------------- */

static EFI_PHYSICAL_ADDRESS alloc_pages_any(UINTN pages) {
    EFI_PHYSICAL_ADDRESS addr = 0;
    EFI_STATUS st = gBS->AllocatePages(0 /* AnyPages */, 2 /* LoaderData */,
                                       pages, &addr);
    if (EFI_ERROR(st))
        return 0;
    return addr;
}

static int alloc_pages_at(EFI_PHYSICAL_ADDRESS at, UINTN pages) {
    EFI_PHYSICAL_ADDRESS addr = at;
    EFI_STATUS st = gBS->AllocatePages(2 /* AllocateAddress */,
                                       2 /* LoaderData */, pages, &addr);
    if (EFI_ERROR(st) || addr != at)
        return -1;
    return 0;
}

/* ---- SFS file reading ------------------------------------------------- */

static void* read_file_sfs_handle(EFI_HANDLE handle, const char* path,
                                  uint64_t* out_size, int aligned16k,
                                  EFI_PHYSICAL_ADDRESS fixed_dst) {
    static EFI_GUID sfs_guid = EFI_SIMPLE_FILE_SYSTEM_PROTOCOL_GUID;
    static EFI_GUID fi_guid = EFI_FILE_INFO_ID;
    CHAR16 wpath[256];
    ascii_to_w(path, wpath, sizeof(wpath) / sizeof(wpath[0]));
    EFI_SIMPLE_FILE_SYSTEM_PROTOCOL* sfs = 0;
    if (handle == 0)
        return 0;
    if (EFI_ERROR(gBS->HandleProtocol(handle, &sfs_guid, (void**)&sfs)) ||
            sfs == 0)
        return 0;
    EFI_FILE_PROTOCOL* root = 0;
    if (EFI_ERROR(sfs->OpenVolume(sfs, (void**)&root)) || root == 0)
        return 0;
    EFI_FILE_PROTOCOL* f = 0;
    if (EFI_ERROR(root->Open(root, &f, wpath, EFI_FILE_MODE_READ, 0)) ||
            f == 0)
        return 0;

    uint8_t info[512];
    UINTN info_size = sizeof(info);
    if (EFI_ERROR(f->GetInfo(f, &fi_guid, &info_size, info))) {
        f->Close(f);
        return 0;
    }
    uint64_t fsize = ((EFI_FILE_INFO_HEAD*)info)->FileSize;

    uint64_t abuf;
    if (fixed_dst != 0) {
        abuf = fixed_dst;
    } else {
        /* EwokOS maps the ramdisk through 16K page tables: keep the buffer
         * 16K aligned (UEFI AllocatePages guarantees only 4K). */
        UINTN extra = aligned16k ? 4 : 0;
        UINTN pages = (fsize + 0x3fff + extra * EFI_PAGE_SIZE) / EFI_PAGE_SIZE;
        if (pages == 0)
            pages = 1;
        EFI_PHYSICAL_ADDRESS buf = alloc_pages_any(pages);
        if (buf == 0) {
            f->Close(f);
            return 0;
        }
        abuf = (buf + 0x3fff) & ~0x3fffULL;
    }

    UINTN rsz = fsize;
    EFI_STATUS st = f->Read(f, &rsz, (void*)(uintptr_t)abuf);
    f->Close(f);
    if (EFI_ERROR(st) || rsz != fsize) {
        con_puts("[am4] read failed for ");
        con_puts(path);
        con_puts("\n");
        return 0;
    }
    *out_size = fsize;
    return (void*)(uintptr_t)abuf;
}

static void* read_file_sfs(const char* path, uint64_t* out_size,
                           int aligned16k, EFI_PHYSICAL_ADDRESS fixed_dst) {
    static EFI_GUID sfs_guid = EFI_SIMPLE_FILE_SYSTEM_PROTOCOL_GUID;
    void* p = 0;
    if (gImageInfo && gImageInfo->DeviceHandle) {
        p = read_file_sfs_handle(gImageInfo->DeviceHandle, path, out_size,
                                 aligned16k, fixed_dst);
        if (p) return p;
    }
    UINTN n = 0;
    EFI_HANDLE* handles = 0;
    if (EFI_ERROR(gBS->LocateHandleBuffer(2, &sfs_guid, 0, &n, &handles)))
        return 0;
    for (UINTN i = 0; i < n; i++) {
        p = read_file_sfs_handle(handles[i], path, out_size, aligned16k,
                                 fixed_dst);
        if (p) break;
    }
    gBS->FreePool(handles);
    return p;
}

#ifndef APPLE_M4_MACBOOKPRO
/* ---- boot dispatcher: one-shot request + start original GRUB --------- */

typedef struct {
    uint64_t Revision;
    EFI_STATUS (*Open)(void* This, void** NewHandle, CHAR16* FileName,
                       uint64_t OpenMode, uint64_t Attributes);
    EFI_STATUS (*Close)(void* This);
    EFI_STATUS (*Delete)(void* This);
    EFI_STATUS (*Read)(void* This, UINTN* BufferSize, void* Buffer);
    EFI_STATUS (*Write)(void* This, UINTN* BufferSize, void* Buffer);
    EFI_STATUS (*GetPosition)(void* This, uint64_t* Position);
    EFI_STATUS (*SetPosition)(void* This, uint64_t Position);
    void* GetInfo;
    void* SetInfo;
    EFI_STATUS (*Flush)(void* This);
} EFI_FILE_FULL;

#define EFI_FILE_MODE_WRITE  2ULL

typedef EFI_STATUS (*LoadImageFn)(BOOLEAN BootPolicy, EFI_HANDLE Parent,
        EFI_DEVICE_PATH_PROTOCOL* DevicePath, void* SourceBuffer,
        UINTN SourceSize, EFI_HANDLE* ImageHandle);
typedef EFI_STATUS (*StartImageFn)(EFI_HANDLE ImageHandle, UINTN* ExitDataSize,
        CHAR16** ExitData);

static int bytes_eq(const uint8_t* a, const char* b, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        if (a[i] != (uint8_t)b[i])
            return 0;
    }
    return 1;
}

static EFI_HANDLE sfs_volume_handle(void) {
    static EFI_GUID sfs_guid = EFI_SIMPLE_FILE_SYSTEM_PROTOCOL_GUID;
    if (gImageInfo && gImageInfo->DeviceHandle)
        return gImageInfo->DeviceHandle;
    UINTN n = 0;
    EFI_HANDLE* handles = 0;
    if (EFI_ERROR(gBS->LocateHandleBuffer(2, &sfs_guid, 0, &n, &handles)) ||
            n == 0)
        return 0;
    EFI_HANDLE h = handles[0];
    gBS->FreePool(handles);
    return h;
}

enum {
    REQ_DEFAULT_EWOKOS = 0,
    REQ_EWOKOS = 1,
    REQ_LINUX = 2,
};

/*
 * Read the optional request marker and consume it on a valid match.
 * Returns the requested boot target, or REQ_DEFAULT_EWOKOS when the marker is
 * absent, malformed, or not writable.
 */
static int request_take(void) {
    static EFI_GUID sfs_guid = EFI_SIMPLE_FILE_SYSTEM_PROTOCOL_GUID;
    EFI_HANDLE h = sfs_volume_handle();
    if (h == 0)
        return REQ_DEFAULT_EWOKOS;
    EFI_SIMPLE_FILE_SYSTEM_PROTOCOL* sfs = 0;
    if (EFI_ERROR(gBS->HandleProtocol(h, &sfs_guid, (void**)&sfs)) ||
            sfs == 0)
        return REQ_DEFAULT_EWOKOS;
    void* root = 0;
    if (EFI_ERROR(sfs->OpenVolume(sfs, &root)) || root == 0)
        return REQ_DEFAULT_EWOKOS;
    EFI_FILE_FULL* f = 0;
    if (EFI_ERROR(((EFI_FILE_FULL*)root)->Open(root, (void**)&f,
            L"\\EFI\\EWOKOS\\request", 1 /* READ */, 0)) || f == 0)
        return REQ_DEFAULT_EWOKOS;
    uint8_t buf[16];
    UINTN sz = sizeof(buf);
    EFI_STATUS st = f->Read(f, &sz, buf);
    f->Close(f);
    if (EFI_ERROR(st))
        return REQ_DEFAULT_EWOKOS;

    int kind = REQ_DEFAULT_EWOKOS;
    if (sz == 7 && bytes_eq(buf, "ewokos\n", 7))
        kind = REQ_EWOKOS;
    else if (sz == 6 && bytes_eq(buf, "linux\n", 6))
        kind = REQ_LINUX;
    else
        return REQ_DEFAULT_EWOKOS;

    /* Consume the request before booting so the marker is one-shot. */
    f = 0;
    if (EFI_ERROR(((EFI_FILE_FULL*)root)->Open(root, (void**)&f,
            L"\\EFI\\EWOKOS\\request", 1 | EFI_FILE_MODE_WRITE, 0)) ||
            f == 0)
        return kind;
    const char cleared[8] = {'c','l','e','a','r','e','d','\n'};
    UINTN wsz = 8;
    st = f->Write(f, &wsz, (void*)cleared);
    f->Flush(f);
    f->Close(f);
    /* Flush volume metadata too: a later hard reset must observe cleared. */
    if (root)
        ((EFI_FILE_FULL*)root)->Flush(root);
    (void)st;
    return kind;
}

static void start_grub(void) {
    static EFI_GUID dp_guid = EFI_DEVICE_PATH_PROTOCOL_GUID;
    static const char* grub_path = "\\EFI\\BOOT\\grubaa64.efi";
    EFI_HANDLE h = 0;
    EFI_STATUS st = EFI_ERROR_BIT;

    /* Preferred: LoadImage by device path so GRUB keeps its volume handle. */
    if (gImageInfo && gImageInfo->DeviceHandle) {
        uint8_t dp[512] __attribute__((aligned(8)));
        uint32_t n = 0;
        EFI_DEVICE_PATH_PROTOCOL* devdp = 0;
        if (!EFI_ERROR(gBS->HandleProtocol(gImageInfo->DeviceHandle,
                        &dp_guid, (void**)&devdp)) && devdp) {
            const uint8_t* p = (const uint8_t*)devdp;
            int ok = 1;
            while (ok) {
                uint8_t type = p[0];
                uint16_t len = (uint16_t)(p[2] | (p[3] << 8));
                if (len < 4 || n + len + 64 > sizeof(dp)) {
                    ok = 0;
                    break;
                }
                if (type == 0x7f)
                    break;
                memcpy(dp + n, p, len);
                n += len;
                p += len;
            }
            if (ok) {
                FILEPATH_DEVICE_PATH* fp = (FILEPATH_DEVICE_PATH*)(dp + n);
                uint16_t plen = 4;
                const char* s = grub_path;
                CHAR16* w = fp->PathName;
                while (*s && plen + 2 < 120) {
                    *w++ = (CHAR16)(uint8_t)*s++;
                    plen += 2;
                }
                *w++ = 0;
                plen += 2;
                fp->Header.Type = 4;
                fp->Header.SubType = 4;
                fp->Header.Length = plen;
                n += plen;
                dp[n++] = 0x7f; dp[n++] = 0xff;
                dp[n++] = 4; dp[n++] = 0;
                st = ((LoadImageFn)gBS->LoadImage)(0, gImage,
                        (EFI_DEVICE_PATH_PROTOCOL*)dp, 0, 0, &h);
                if (EFI_ERROR(st))
                    h = 0;
            }
        }
    }

    /* Fallback: load the GRUB image into memory and LoadImage from buffer. */
    if (h == 0) {
        uint64_t gsz = 0;
        void* gbuf = read_file_sfs(grub_path, &gsz, 0, 0);
        if (gbuf != 0 && gsz != 0) {
            st = ((LoadImageFn)gBS->LoadImage)(0, gImage, 0, gbuf,
                    (UINTN)gsz, &h);
            if (EFI_ERROR(st))
                h = 0;
        }
    }
    if (h == 0) {
        con_puts("[am4] GRUB image load failed\n");
        return;
    }
    UINTN esz = 0;
    CHAR16* edata = 0;
    st = ((StartImageFn)gBS->StartImage)(h, &esz, &edata);
    con_puts("[am4] GRUB returned st=");
    con_hex(st);
    con_puts("\n");
}
#endif /* !APPLE_M4_MACBOOKPRO */

/* ---- FDT helpers (model + chosen simple framebuffer fallback) -------- */

static uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static int str_eq(const char* s, const char* lit) {
    while (*lit && *s == *lit) { s++; lit++; }
    return *lit == 0 && *s == 0;
}

static int str_contains(const uint8_t* s, uint32_t len, const char* needle) {
    uint32_t nlen = (uint32_t)slen(needle);
    if (nlen > len)
        return 0;
    for (uint32_t i = 0; i + nlen <= len; i++) {
        uint32_t j = 0;
        while (j < nlen && s[i + j] == (uint8_t)needle[j]) j++;
        if (j == nlen)
            return 1;
    }
    return 0;
}

typedef struct {
    int valid;
    uint64_t base;
    uint64_t size;
    uint32_t width, height, stride;
    uint32_t fmt; /* 0=x8r8g8b8 (XRGB8888), 1=x8b8g8r8 */
} fdt_fb_t;

typedef struct {
    uint32_t count;
    uint64_t mpidr[APPLE_M4_MAX_CPUS];
    uint64_t release[APPLE_M4_MAX_CPUS];
} fdt_cpus_t;

static void fdt_parse(const uint8_t* fdt, uint64_t fdt_size,
                      char* model, uint32_t model_cap, fdt_fb_t* fb,
                      uint8_t* eth_mac, uint8_t* wifi_mac, uint8_t* bt_mac,
                      uint8_t* eth_bus, uint8_t* eth_bus_end,
                      fdt_cpus_t* cpus) {
    memset(fb, 0, sizeof(*fb));
    if (eth_mac) memset(eth_mac, 0, 6);
    if (wifi_mac) memset(wifi_mac, 0, 6);
    if (bt_mac) memset(bt_mac, 0, 6);
    if (eth_bus) *eth_bus = 0xff;
    if (eth_bus_end) *eth_bus_end = 0xff;
    if (cpus) memset(cpus, 0, sizeof(*cpus));
    if (fdt == 0 || fdt_size < 40 || be32(fdt) != 0xd00dfeed)
        return;
    uint32_t totalsize = be32(fdt + 4);
    if (totalsize > fdt_size)
        totalsize = (uint32_t)fdt_size;
    uint32_t off_struct = be32(fdt + 8);
    uint32_t off_strings = be32(fdt + 12);
    uint32_t size_strings = be32(fdt + 32);
    if (off_struct >= totalsize || off_strings >= totalsize)
        return;
    if (off_strings + size_strings > totalsize)
        size_strings = totalsize - off_strings;

    const uint8_t* strings = fdt + off_strings;
    uint32_t pos = off_struct;
    int depth = 0;
    uint32_t br_start[32], br_end[32];
    for (uint32_t i = 0; i < 32; i++)
        br_start[i] = br_end[i] = 0xffffffffu;
    int node_is_fb = 0;
    int node_is_cpu = 0;
    int node_kind = 0; /* 1=ethernet, 2=wifi, 3=bluetooth */
    int node_compat_simplefb = 0;
    uint32_t cur_w = 0, cur_h = 0, cur_stride = 0, cur_fmt = 0;
    uint64_t cur_base = 0, cur_size = 0;
    int cur_has_reg = 0;
    uint64_t cur_cpu_mpidr = 0, cur_cpu_release = 0;
    int cur_has_cpu_mpidr = 0, cur_has_cpu_release = 0;

    while (pos + 4 <= totalsize) {
        uint32_t tok = be32(fdt + pos);
        pos += 4;
        if (tok == 1) { /* BEGIN_NODE */
            const char* name = (const char*)(fdt + pos);
            uint32_t nlen = 0;
            while (pos + nlen < totalsize && fdt[pos + nlen] != 0)
                nlen++;
            pos += (nlen + 4) & ~3u;
            depth++;
            if (depth < 32) {
                br_start[depth] = 0xffffffffu;
                br_end[depth] = 0xffffffffu;
            }
            node_kind = 0;
            if (str_contains((const uint8_t*)name, nlen, "ethernet@"))
                node_kind = 1;
            else if (str_contains((const uint8_t*)name, nlen, "wifi@"))
                node_kind = 2;
            else if (str_contains((const uint8_t*)name, nlen, "bluetooth@"))
                node_kind = 3;
            if (node_kind == 1 && depth >= 2 && depth < 32 &&
                    br_start[depth - 1] != 0xffffffffu &&
                    br_end[depth - 1] != 0xffffffffu) {
                uint32_t bs = br_start[depth - 1];
                uint32_t be = br_end[depth - 1];
                if (be < bs) { uint32_t t = bs; bs = be; be = t; }
                if (bs < 16 && be < 16) {
                    if (eth_bus) *eth_bus = (uint8_t)bs;
                    if (eth_bus_end) *eth_bus_end = (uint8_t)be;
                }
            }
            node_is_fb = (depth >= 2 && slen(name) >= 11 &&
                          str_contains((const uint8_t*)name, nlen,
                                       "framebuffer@"));
            node_is_cpu = (depth == 3 && nlen >= 4 &&
                           name[0] == 'c' && name[1] == 'p' &&
                           name[2] == 'u' && name[3] == '@');
            node_compat_simplefb = 0;
            cur_w = cur_h = cur_stride = 0;
            cur_fmt = 0;
            cur_base = cur_size = 0;
            cur_has_reg = 0;
            cur_cpu_mpidr = cur_cpu_release = 0;
            cur_has_cpu_mpidr = cur_has_cpu_release = 0;
        } else if (tok == 2) { /* END_NODE */
            if (node_is_fb && node_compat_simplefb && cur_has_reg &&
                    cur_w && cur_h && cur_stride) {
                fb->valid = 1;
                fb->base = cur_base;
                fb->size = cur_size;
                fb->width = cur_w;
                fb->height = cur_h;
                fb->stride = cur_stride;
                fb->fmt = cur_fmt;
            }
            if (node_is_cpu && cur_has_cpu_mpidr && cpus &&
                    cpus->count < APPLE_M4_MAX_CPUS) {
                uint32_t idx = cpus->count++;
                cpus->mpidr[idx] = cur_cpu_mpidr;
                cpus->release[idx] = cur_has_cpu_release ?
                        cur_cpu_release : 0;
            }
            depth--;
        } else if (tok == 3) { /* PROP */
            if (pos + 8 > totalsize)
                break;
            uint32_t plen = be32(fdt + pos);
            uint32_t nameoff = be32(fdt + pos + 4);
            pos += 8;
            if (pos + plen > totalsize)
                break;
            const uint8_t* data = fdt + pos;
            if (nameoff < size_strings) {
                const char* pname = (const char*)(strings + nameoff);
                if (depth == 1 && model && model_cap > 1 &&
                        str_contains(strings + nameoff,
                                     (uint32_t)slen(pname), "model")) {
                    uint32_t i = 0;
                    for (; i + 1 < model_cap && i < plen && data[i]; i++)
                        model[i] = (char)data[i];
                    model[i] = 0;
                }
                if (depth >= 2 && plen == 6 &&
                        str_eq(pname, "local-mac-address")) {
                    if (node_kind == 1 && eth_mac)
                        memcpy(eth_mac, data, 6);
                    else if (node_kind == 2 && wifi_mac)
                        memcpy(wifi_mac, data, 6);
                }
                if (depth >= 2 && plen == 6 &&
                        str_eq(pname, "local-bd-address") &&
                        node_kind == 3 && bt_mac) {
                    memcpy(bt_mac, data, 6);
                }
                if (depth >= 1 && depth < 32 && plen >= 8 &&
                        str_eq(pname, "bus-range")) {
                    br_start[depth] = be32(data);
                    br_end[depth] = be32(data + 4);
                }
                if (node_is_cpu) {
                    if (str_eq(pname, "reg")) {
                        if (plen >= 8)
                            cur_cpu_mpidr = ((uint64_t)be32(data) << 32) |
                                    be32(data + 4);
                        else if (plen >= 4)
                            cur_cpu_mpidr = be32(data);
                        if (plen >= 4)
                            cur_has_cpu_mpidr = 1;
                    } else if (str_eq(pname, "cpu-release-addr")) {
                        if (plen >= 8)
                            cur_cpu_release = ((uint64_t)be32(data) << 32) |
                                    be32(data + 4);
                        else if (plen >= 4)
                            cur_cpu_release = be32(data);
                        if (plen >= 4)
                            cur_has_cpu_release = 1;
                    }
                }
                if (node_is_fb) {
                    if (str_contains((const uint8_t*)pname,
                                     (uint32_t)slen(pname),
                                     "compatible") &&
                            str_contains(data, plen, "simple-framebuffer"))
                        node_compat_simplefb = 1;
                    else if (str_contains((const uint8_t*)pname,
                                          (uint32_t)slen(pname), "width") &&
                            plen >= 4)
                        cur_w = be32(data);
                    else if (str_contains((const uint8_t*)pname,
                                          (uint32_t)slen(pname), "height") &&
                            plen >= 4)
                        cur_h = be32(data);
                    else if (str_contains((const uint8_t*)pname,
                                          (uint32_t)slen(pname), "stride") &&
                            plen >= 4)
                        cur_stride = be32(data);
                    else if (str_contains((const uint8_t*)pname,
                                          (uint32_t)slen(pname), "format")) {
                        if (str_contains(data, plen, "b8g8r8"))
                            cur_fmt = 1;
                        else
                            cur_fmt = 0;
                    }
                    else if (str_contains((const uint8_t*)pname,
                                          (uint32_t)slen(pname), "reg") &&
                            plen >= 16) {
                        cur_base = ((uint64_t)be32(data) << 32) | be32(data + 4);
                        cur_size = ((uint64_t)be32(data + 8) << 32) |
                                   be32(data + 12);
                        cur_has_reg = 1;
                    }
                }
            }
            pos += (plen + 3) & ~3u;
        } else if (tok == 4) { /* NOP */
        } else if (tok == 9) { /* END */
            break;
        } else {
            break;
        }
    }
}

/* ---- memory map ------------------------------------------------------- */

static EFI_MEMORY_DESCRIPTOR* g_memmap;
static UINTN g_memmap_size;
static UINTN g_memmap_dsize;
static UINTN g_memmap_key;

static int get_memory_map(void) {
    UINTN size = 0;
    EFI_STATUS st = gBS->GetMemoryMap(&size, 0, &g_memmap_key,
                                      &g_memmap_dsize, 0);
    if (st != EFI_BUFFER_TOO_SMALL && EFI_ERROR(st))
        return -1;
    for (int i = 0; i < 8; i++) {
        size += 8 * EFI_PAGE_SIZE;
        UINTN pages = (size + EFI_PAGE_SIZE - 1) / EFI_PAGE_SIZE;
        EFI_PHYSICAL_ADDRESS buf = alloc_pages_any(pages);
        if (buf == 0)
            return -1;
        g_memmap = (EFI_MEMORY_DESCRIPTOR*)(uintptr_t)buf;
        UINTN sz = pages * EFI_PAGE_SIZE;
        st = gBS->GetMemoryMap(&sz, g_memmap, &g_memmap_key,
                               &g_memmap_dsize, 0);
        if (!EFI_ERROR(st)) {
            g_memmap_size = sz;
            return 0;
        }
        if (st != EFI_BUFFER_TOO_SMALL)
            return -1;
        size = sz;
    }
    return -1;
}

static int mem_usable(uint32_t t) {
    return t == 1 || t == 2 || t == 3 || t == 4 || t == 7 || t == 13;
}

static uint64_t memory_ram_size(void) {
    uint64_t total = 0;
    uint32_t count = (uint32_t)(g_memmap_size / g_memmap_dsize);
    for (uint32_t i = 0; i < count; i++) {
        EFI_MEMORY_DESCRIPTOR* d =
            (EFI_MEMORY_DESCRIPTOR*)((uint8_t*)g_memmap + i * g_memmap_dsize);
        if (d->PhysicalStart < APPLE_M4_RAM_BASE ||
                d->PhysicalStart >= (1ULL << 44))
            continue;
        if (d->Type == 11 || d->Type == 12)
            continue;
        total += d->NumberOfPages * EFI_PAGE_SIZE;
    }
    if (total < 256ULL * 1024 * 1024)
        return APPLE_M4_RAM_SIZE;
    return total;
}

/* ---- cache + final jump ---------------------------------------------- */

static void cache_clean(void* start, uint64_t size) {
    uint64_t line;
    __asm__ volatile("mrs %0, CTR_EL0" : "=r"(line));
    uint64_t dmin = 4u << ((line >> 16) & 0xF);
    uint64_t addr = (uint64_t)start & ~(dmin - 1);
    uint64_t end = (uint64_t)start + size;
    for (; addr < end; addr += dmin)
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

static void cache_sync_icache(void) {
    __asm__ volatile("ic iallu" ::: "memory");
    __asm__ volatile("dsb sy" ::: "memory");
    __asm__ volatile("isb" ::: "memory");
}

static void __attribute__((noreturn)) jump_no_mmu(uint64_t entry) {
#if defined(APPLE_M4_MACBOOKPRO) && !defined(APPLE_M4_QEMU_TEST)
    register uint64_t x1 __asm__("x1") = entry;
    register uint64_t wdt __asm__("x2") = WDT_BASE;
    register uint32_t bite __asm__("w3") =
        (uint32_t)(WDT_REF_HZ * WDT_KERNEL_S);
    register uint32_t ctrl __asm__("w4") = 4u; /* RESET_EN */
    __asm__ volatile(
        "msr daifset, #0xf\n"
        "mrs x0, sctlr_el1\n"
        "bic x0, x0, #1\n"
        "bic x0, x0, #(1 << 2)\n"
        "bic x0, x0, #(1 << 12)\n"
        "msr sctlr_el1, x0\n"
        "isb\n"
        "dsb sy\n"
        /* Arm WD1 with MMU/caches off (physical write, no mapping needed). */
        "str wzr, [x2, #0x10]\n"
        "str w3, [x2, #0x14]\n"
        "dsb sy\n"
        "str w4, [x2, #0x1c]\n"
        "dsb sy\n"
        "br x1\n"
        :: "r"(x1), "r"(wdt), "r"(bite), "r"(ctrl)
        : "x0", "memory");
#else
    register uint64_t x1 __asm__("x1") = entry;
    __asm__ volatile(
        "msr daifset, #0xf\n"
        "mrs x0, sctlr_el1\n"
        "bic x0, x0, #1\n"
        "bic x0, x0, #(1 << 2)\n"
        "bic x0, x0, #(1 << 12)\n"
        "msr sctlr_el1, x0\n"
        "isb\n"
        "dsb sy\n"
        "br x1\n"
        :: "r"(x1) : "x0", "memory");
#endif
    for (;;) __asm__ volatile("wfi");
}

/* ---- main ------------------------------------------------------------- */

uint64_t efi_main(EFI_HANDLE ImageHandle, EFI_SYSTEM_TABLE* SystemTable) {
    static EFI_GUID li_guid = EFI_LOADED_IMAGE_PROTOCOL_GUID;
    static EFI_GUID gop_guid = EFI_GRAPHICS_OUTPUT_PROTOCOL_GUID;
    static EFI_GUID dtb_guid = EFI_DTB_TABLE_GUID;

    gImage = ImageHandle;
    gST = SystemTable;
    gBS = SystemTable->BootServices;
    if (!EFI_ERROR(gBS->HandleProtocol(ImageHandle, &li_guid,
                    (void**)&gImageInfo)))
        ;
    else
        gImageInfo = 0;

#ifndef APPLE_M4_MACBOOKPRO
    int req = request_take();
    if (req == REQ_LINUX) {
        con_puts("[am4] maintenance request -> starting GRUB\n");
        start_grub();
        fatal_reset("GRUB returned");
    }
    con_puts("\n[am4] EwokOS boot loader\n");
    if (req == REQ_EWOKOS)
        con_puts("[am4] ewokos request consumed -> EwokOS\n");
    else
        con_puts("[am4] default boot -> EwokOS\n");
#else
    con_puts("\n[am4] EwokOS boot loader\n");
    con_puts("[am4] permanent boot -> EwokOS\n");
#endif

    if (get_memory_map() != 0)
        fatal_reset("GetMemoryMap failed");

    /* Reserve bootinfo + kernel core region (also covers kernel BSS and the
     * page-table/kmalloc pools that follow it in physical memory). */
    uint64_t core_len = (APPLE_M4_KERNEL_PHYS + KERNEL_CORE_LEN) -
                        APPLE_M4_EFI_IO_PHYS;
    UINTN core_pages = (core_len + EFI_PAGE_SIZE - 1) / EFI_PAGE_SIZE;
    if (alloc_pages_at(APPLE_M4_EFI_IO_PHYS, core_pages) != 0)
        fatal_reset("kernel core region not conventional");

    /* Kernel binary straight into its fixed link address. */
    uint64_t ksize = 0;
    void* kbuf = read_file_sfs(KERNEL_NAME, &ksize, 1,
                               APPLE_M4_KERNEL_PHYS);
    if (kbuf == 0)
        fatal_reset("KERNEL.BIN not found");
    if (ksize > KERNEL_MAX_SIZE)
        fatal_reset("KERNEL.BIN too large");
    con_puts("[am4] kernel ");
    con_dec(ksize);
    con_puts(" bytes @");
    con_hex(APPLE_M4_KERNEL_PHYS);
    con_puts("\n");

    /* Initramfs into a 16K-aligned UEFI allocation. */
    uint64_t rsize = 0;
    void* rbuf = read_file_sfs(INITRAMFS_NAME, &rsize, 1, 0);
    if (rbuf == 0)
        fatal_reset("INITRAMFS.IMG not found");
    con_puts("[am4] initramfs ");
    con_dec(rsize);
    con_puts(" bytes @");
    con_hex((uint64_t)(uintptr_t)rbuf);
    con_puts("\n");

    /* Framebuffer: UEFI GOP is authoritative; DT chosen simple-framebuffer
     * is only a fallback when the GOP protocol has no linear framebuffer. */
    uint64_t fb_addr = 0;
    uint32_t fb_w = 0, fb_h = 0, fb_pitch = 0, fb_fmt = 0;
    uint32_t fb_rmask = 0, fb_gmask = 0, fb_bmask = 0;
    EFI_GRAPHICS_OUTPUT_PROTOCOL* gop = 0;
    if (!EFI_ERROR(gBS->LocateProtocol(&gop_guid, 0, (void**)&gop)) &&
            gop && gop->Mode && gop->Mode->Info &&
            gop->Mode->FrameBufferBase != 0) {
        EFI_GOP_MODE* m = gop->Mode;
        fb_addr = m->FrameBufferBase;
        fb_w = m->Info->HorizontalResolution;
        fb_h = m->Info->VerticalResolution;
        fb_pitch = m->Info->PixelsPerScanLine * 4;
        fb_fmt = m->Info->PixelFormat;
        fb_rmask = m->Info->PixelInformation[0];
        fb_gmask = m->Info->PixelInformation[1];
        fb_bmask = m->Info->PixelInformation[2];
    }

    char model[32];
    for (uint32_t i = 0; i < sizeof(model); i++) model[i] = 0;
    const uint8_t* fdt = 0;
    uint64_t fdt_size = 0;
    {
        void* p = 0;
        if (!EFI_ERROR(gBS->LocateProtocol(&dtb_guid, 0, &p)) && p) {
            fdt = (const uint8_t*)p;
            fdt_size = 2 * 1024 * 1024; /* bounded by totalsize check below */
        } else if (gST->ConfigurationTable) {
            for (UINTN i = 0; i < gST->NumberOfTableEntries; i++) {
                EFI_GUID* g = &gST->ConfigurationTable[i].VendorGuid;
                if (g->Data1 == 0xb1b621d5 && g->Data2 == 0xf19c &&
                        g->Data3 == 0x41a5) {
                    fdt = (const uint8_t*)gST->ConfigurationTable[i].VendorTable;
                    fdt_size = 2 * 1024 * 1024;
                }
            }
        }
    }
    fdt_fb_t fdtfb;
    memset(&fdtfb, 0, sizeof(fdtfb));
    fdt_cpus_t fdtcpus;
    memset(&fdtcpus, 0, sizeof(fdtcpus));
    uint8_t eth_mac[6], wifi_mac[6], bt_mac[6];
    uint8_t eth_bus = 0xff, eth_bus_end = 0xff;
    memset(eth_mac, 0, sizeof(eth_mac));
    memset(wifi_mac, 0, sizeof(wifi_mac));
    memset(bt_mac, 0, sizeof(bt_mac));
    if (fdt) {
        uint32_t totalsize = be32(fdt + 4);
        if (totalsize >= 40 && totalsize < 4 * 1024 * 1024)
            fdt_size = totalsize;
        else
            fdt = 0;
    }
    if (fdt)
        fdt_parse(fdt, fdt_size, model, sizeof(model), &fdtfb,
                  eth_mac, wifi_mac, bt_mac, &eth_bus, &eth_bus_end,
                  &fdtcpus);
    if (model[0] == 0) {
#ifdef APPLE_M4_MACBOOKPRO
        const char* def = "Apple MacBook Pro (M4, 2024)";
#else
        const char* def = "Apple Mac mini (M4, 2024)";
#endif
        uint32_t i = 0;
        for (; i + 1 < sizeof(model) && def[i]; i++) model[i] = def[i];
        model[i] = 0;
    }
    /* DT fallback only if the GOP did not provide a usable linear buffer. */
    if (fb_addr == 0 && fdtfb.valid) {
        fb_addr = fdtfb.base;
        fb_w = fdtfb.width;
        fb_h = fdtfb.height;
        fb_pitch = fdtfb.stride;
        /* DT x8r8g8b8 -> GOP PixelBlueGreenRedReserved (1);
         * DT x8b8g8r8 -> GOP PixelRedGreenBlueReserved (0). */
        fb_fmt = fdtfb.fmt ? 0 : 1;
    }
    if (fb_addr == 0) {
#ifndef APPLE_M4_QEMU_TEST
        fb_addr = APPLE_M4_FB_DEFAULT_PHYS;
        fb_w = APPLE_M4_FB_DEFAULT_W;
        fb_h = APPLE_M4_FB_DEFAULT_H;
        fb_pitch = APPLE_M4_FB_DEFAULT_PITCH;
#endif
        /* Default simple-framebuffer is x8r8g8b8 (BGRX). */
        fb_fmt = 1;
    }
    con_puts("[am4] fb ");
    con_hex(fb_addr);
    con_puts(" ");
    con_dec(fb_w);
    con_puts("x");
    con_dec(fb_h);
    con_puts(" pitch=");
    con_dec(fb_pitch);
    con_puts("\n");

    /* Log everything that needs UEFI services BEFORE the final memory map
     * query, so the map key stays valid for the first ExitBootServices call. */
    con_puts("[am4] EBS -> kernel\n");
    /* No more UEFI BootServices calls that may allocate memory after the
     * final GetMemoryMap. */

    /* Final memory map (last UEFI allocation before filling bootinfo). */
    if (get_memory_map() != 0)
        fatal_reset("final GetMemoryMap failed");

    apple_m4_bootinfo_t* bi =
        (apple_m4_bootinfo_t*)(uintptr_t)APPLE_M4_BOOTINFO_PHYS;
    memset(bi, 0, sizeof(*bi));
    uint8_t* map_dst = (uint8_t*)(uintptr_t)(APPLE_M4_BOOTINFO_PHYS + 0x1000);
    uint64_t map_cap = APPLE_M4_BOOTINFO_SIZE - 0x1000 - APPLE_M4_SCRATCH_SIZE;
    uint64_t map_copy = g_memmap_size;
    if (map_copy > map_cap)
        fatal_reset("memory map too large");
    memcpy(map_dst, g_memmap, map_copy);

    bi->magic = APPLE_M4_BOOTINFO_MAGIC;
    bi->version = APPLE_M4_BOOTINFO_VERSION;
    bi->ram_base = APPLE_M4_RAM_BASE;
    bi->ram_size = memory_ram_size();
    bi->fb_addr = fb_addr;
    bi->fb_width = fb_w;
    bi->fb_height = fb_h;
    bi->fb_pitch = fb_pitch;
    bi->fb_bpp = 32;
    bi->fb_format = fb_fmt;
    bi->fb_red_mask = fb_rmask;
    bi->fb_green_mask = fb_gmask;
    bi->fb_blue_mask = fb_bmask;
    bi->rd_base = (uint64_t)(uintptr_t)rbuf;
    bi->rd_size = rsize;
    bi->rd_flags = APPLE_M4_RD_FLAG_BOOT_ONLY;
    bi->boot_source = APPLE_M4_BOOT_SOURCE_ESP;
    bi->kernel_phys = APPLE_M4_KERNEL_PHYS;
    bi->kernel_size = ksize;
    bi->memmap_addr = (uint64_t)(uintptr_t)map_dst;
    bi->memmap_count = (uint32_t)(map_copy / g_memmap_dsize);
    bi->memmap_dsize = (uint32_t)g_memmap_dsize;
    bi->dtb_addr = (uint64_t)(uintptr_t)fdt;
    bi->dtb_size = fdt_size;
    bi->efi_system_table = (uint64_t)(uintptr_t)gST;
    bi->efi_runtime_services = (uint64_t)(uintptr_t)gST->RuntimeServices;
    {
        uint32_t i = 0;
        for (; i + 1 < sizeof(bi->model) && model[i]; i++)
            bi->model[i] = model[i];
        bi->model[i] = 0;
    }
    for (int i = 0; i < 6; i++) {
        bi->eth_mac[i] = eth_mac[i];
        bi->wifi_mac[i] = wifi_mac[i];
        bi->bt_mac[i] = bt_mac[i];
    }
    bi->eth_pci_bus = eth_bus;
    bi->eth_pci_bus_end = eth_bus_end;
    bi->cpu_count = fdtcpus.count;
    for (uint32_t i = 0; i < fdtcpus.count && i < APPLE_M4_MAX_CPUS; i++) {
        bi->cpu_mpidr[i] = fdtcpus.mpidr[i];
        bi->cpu_release[i] = fdtcpus.release[i];
    }
    {
        uint32_t count = (uint32_t)(g_memmap_size / g_memmap_dsize);
        for (uint32_t i = 0; i < count && bi->resv_count < APPLE_M4_MAX_RESV;
             i++) {
            EFI_MEMORY_DESCRIPTOR* d =
                (EFI_MEMORY_DESCRIPTOR*)((uint8_t*)g_memmap +
                                         i * g_memmap_dsize);
            uint64_t start = d->PhysicalStart;
            uint64_t end = start + d->NumberOfPages * EFI_PAGE_SIZE;
            if (mem_usable(d->Type))
                continue;
            if (end <= APPLE_M4_RAM_BASE || start >= (1ULL << 44))
                continue;
            if (start < APPLE_M4_RAM_BASE)
                start = APPLE_M4_RAM_BASE;
            if (end > (1ULL << 44))
                end = 1ULL << 44;
            bi->resv[bi->resv_count].base = start;
            bi->resv[bi->resv_count].size = end - start;
            bi->resv_count++;
        }
    }

    cache_clean((void*)(uintptr_t)APPLE_M4_KERNEL_PHYS, ksize);
    cache_clean((void*)(uintptr_t)APPLE_M4_BOOTINFO_PHYS,
                APPLE_M4_BOOTINFO_SIZE);
    if (rbuf && rsize)
        cache_clean(rbuf, rsize);
    cache_sync_icache();

    EFI_STATUS ebs = gBS->ExitBootServices(ImageHandle, g_memmap_key);
    if (EFI_ERROR(ebs)) {
        if (get_memory_map() != 0)
            fatal_reset("EBS remap failed");
        ebs = gBS->ExitBootServices(ImageHandle, g_memmap_key);
        if (EFI_ERROR(ebs))
            fatal_reset("ExitBootServices failed");
    }

    jump_no_mmu(APPLE_M4_KERNEL_PHYS);
}
