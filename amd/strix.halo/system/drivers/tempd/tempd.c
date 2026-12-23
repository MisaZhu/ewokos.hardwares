/* Real SMN/EC temperature and fan character device: /dev/temp0. */
#include <bsp/x86_pio.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/kernel_tic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define AMD_SMN_INDEX 0x60
#define AMD_SMN_DATA  0x64
#define ZEN_REPORTED_TEMP_CTRL_BASE 0x00059800u
#define ZEN_CUR_TEMP_SHIFT 21
#define ZEN_CUR_TEMP_RANGE_SEL_MASK (1u << 19)
#define ZEN_CUR_TEMP_TJ_SEL_MASK 0x00030000u

#define EC_DATA 0x62
#define EC_SC   0x66
#define EC_IBF  0x02
#define EC_OBF  0x01
#define EC_RD   0x80

static int smn_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t addr,
        uint32_t *val) {
    x86_pci_write32(bus, dev, fn, AMD_SMN_INDEX, addr);
    uint32_t v = x86_pci_read32(bus, dev, fn, AMD_SMN_DATA);
    if(v == 0xffffffffu)
        return -1;
    *val = v;
    return 0;
}

static int wait_ibf(void) {
    for(int i = 0; i < 100000; i++) {
        if(!(x86_inb(EC_SC) & EC_IBF))
            return 0;
        usleep(1);
    }
    return -1;
}

static int ec_read_ram(uint8_t addr, uint8_t *val) {
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_SC, EC_RD);
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_DATA, addr);
    for(int i = 0; i < 100000; i++) {
        uint8_t s = x86_inb(EC_SC);
        if(s & EC_OBF) {
            *val = x86_inb(EC_DATA);
            return 0;
        }
        usleep(1);
    }
    return -1;
}

#define TEMP_CACHE_MS 50u
static uint64_t _cache_ms;
static int _cache_ok;
static int32_t _cache_mc;
static uint8_t _cache_eb[6];
static int _cache_ec_ok;

static int temp_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)p;
    if(size <= 0 || offset != 0)
        return 0;
    uint64_t now = kernel_tic_ms(0);
    if(!_cache_ok || now - _cache_ms >= TEMP_CACHE_MS) {
        uint32_t raw = 0;
        int32_t mc = -1;
        if(smn_read(0, 0, 0, ZEN_REPORTED_TEMP_CTRL_BASE, &raw) == 0) {
            mc = (int32_t)(raw >> ZEN_CUR_TEMP_SHIFT) * 125;
            if((raw & ZEN_CUR_TEMP_RANGE_SEL_MASK) ||
                    (raw & ZEN_CUR_TEMP_TJ_SEL_MASK) == ZEN_CUR_TEMP_TJ_SEL_MASK)
                mc -= 49000;
        }
        uint8_t eb[6] = {0};
        int ec_ok = 1;
        const uint8_t addrs[6] = {0x37, 0x62, 0x76, 0x77, 0x78, 0x79};
        for(int i = 0; i < 6; i++) {
            if(ec_read_ram(addrs[i], &eb[i]) != 0) {
                ec_ok = 0;
                break;
            }
        }
        _cache_mc = mc;
        memcpy(_cache_eb, eb, sizeof(eb));
        _cache_ec_ok = ec_ok;
        _cache_ms = now;
        _cache_ok = 1;
    }
    int32_t mc = _cache_mc;
    const uint8_t *eb = _cache_eb;
    int ec_ok = _cache_ec_ok;
    unsigned fan1 = ((unsigned)eb[2] << 8) | eb[3];
    unsigned fan2 = ((unsigned)eb[4] << 8) | eb[5];
    char line[160];
    int len;
    if(mc >= 0)
        len = snprintf(line, sizeof(line),
                "tctl_mc=%d ec_tctl=%u aux_temp=%u fan1_rpm=%u fan2_rpm=%u ec=%d\n",
                (int)mc, (unsigned)eb[1], (unsigned)eb[0], fan1, fan2, ec_ok);
    else
        len = snprintf(line, sizeof(line),
                "tctl_mc=error ec_tctl=%u aux_temp=%u fan1_rpm=%u fan2_rpm=%u ec=%d\n",
                (unsigned)eb[1], (unsigned)eb[0], fan1, fan2, ec_ok);
    if(len < 0)
        return 0;
    if(len > size)
        len = size;
    memcpy(buf, line, (size_t)len);
    return len;
}

int main(int argc, char **argv) {
    const char *mnt = argc > 1 ? argv[1] : "/dev/temp0";
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.desc[0] = 't'; dev.desc[1] = 'e'; dev.desc[2] = 'm';
    dev.desc[3] = 'p'; dev.desc[4] = 'd'; dev.desc[5] = 0;
    dev.read = temp_read;
    device_run(&dev, mnt, FS_TYPE_CHAR, 0444, false);
    return 0;
}
