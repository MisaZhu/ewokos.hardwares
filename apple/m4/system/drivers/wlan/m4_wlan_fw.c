#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ewoksys/klog.h>
#include <sysinfo.h>
#include <apple_m4_platform.h>
#include <types.h>
#include "brcm/firmware.h"

/* displayd/adt.h pulls displayd/types.h, whose u64/s64 clash with wlan's
 * types.h; declare the one ADT entry point we need instead (plat_adt_stub.o
 * is linked into wland). */
extern bool adt_is_compatible(const void* adt, int nodeoffset, const char* compat);

#define FW_DIR "/etc/firmware/brcm/"

const char* brcmf_fw_variant(void) {
    /* Runtime board identity from the ADT stub (m1n1 device tree when
     * present): MacBook Pro J604/J713 -> guam, Mac mini J773g -> sakhalin. */
    if (adt_is_compatible(NULL, 0, "J604") || adt_is_compatible(NULL, 0, "J713"))
        return "guam";
    return "sakhalin";
}

static uint8_t* _clm;
static uint32_t _clm_len;
static uint8_t* _txcap;
static uint32_t _txcap_len;
static int _clm_tried;
static int _txcap_tried;

static uint8_t* load_blob(const char* path, uint32_t* len) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        klog("wland: open %s failed\n", path);
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) {
        fclose(f);
        return NULL;
    }
    uint8_t* b = (uint8_t*)malloc((size_t)sz);
    if (!b) {
        fclose(f);
        return NULL;
    }
    size_t n = fread(b, 1, (size_t)sz, f);
    fclose(f);
    if (n != (size_t)sz) {
        free(b);
        return NULL;
    }
    *len = (uint32_t)sz;
    return b;
}

uint8_t* brcmf_fw_get_clm(uint32_t* len) {
    if (!_clm_tried) {
        char path[128];
        snprintf(path, sizeof(path), FW_DIR "brcmfmac4388c2-pcie.apple,%s.clm_blob",
                brcmf_fw_variant());
        _clm_tried = 1;
        _clm = load_blob(path, &_clm_len);
    }
    if (len)
        *len = _clm ? _clm_len : 0;
    return _clm;
}

uint8_t* brcmf_fw_get_txcap(uint32_t* len) {
    if (!_txcap_tried) {
        char path[128];
        snprintf(path, sizeof(path), FW_DIR "brcmfmac4388c2-pcie.apple,%s.txcap_blob",
                brcmf_fw_variant());
        _txcap_tried = 1;
        _txcap = load_blob(path, &_txcap_len);
    }
    if (len)
        *len = _txcap ? _txcap_len : 0;
    return _txcap;
}

bool brcmf_fw_get_macaddr(uint8_t mac[6]) {
    sys_info_t si;
    if (sys_get_sys_info(&si) != 0 || !si.platform_data)
        return false;
    const apple_m4_platform_data_t* pd =
        (const apple_m4_platform_data_t*)si.platform_data;
    uint8_t any = 0;
    for (int i = 0; i < 6; i++)
        any |= pd->wifi_mac[i];
    if (!any)
        return false;
    memcpy(mac, pd->wifi_mac, 6);
    return true;
}

void brcmf_sync_init(void) {
}

char* brcmf_chip_name(uint32_t id, uint32_t rev, char* buf, uint32_t len) {
    if (buf && len) {
        if (id > 0xa000 || id < 0x4000)
            snprintf(buf, len, "BCM%d/%u", (int)id, (unsigned)rev);
        else
            snprintf(buf, len, "BCM%x/%u", (unsigned)id, (unsigned)rev);
    }
    return buf;
}
