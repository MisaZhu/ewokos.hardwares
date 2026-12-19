/* SMN temperature probe via AMD data fabric index/data config registers. */
#include <bsp/x86_pio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define AMD_SMN_INDEX 0x60
#define AMD_SMN_DATA  0x64
#define ZEN_REPORTED_TEMP_CTRL_BASE 0x00059800u
#define ZEN_CUR_TEMP_SHIFT 21
#define ZEN_CUR_TEMP_RANGE_SEL_MASK (1u << 19)
#define ZEN_CUR_TEMP_TJ_SEL_MASK 0x00030000u

static int smn_read(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t addr,
        uint32_t *val) {
    x86_pci_write32(bus, dev, fn, AMD_SMN_INDEX, addr);
    uint32_t v = x86_pci_read32(bus, dev, fn, AMD_SMN_DATA);
    if(v == 0xffffffffu)
        return -1;
    *val = v;
    return 0;
}

int main(void) {
    uint32_t raw = 0;
    uint8_t bus = 0x00, dev = 0x00, fn = 0x00;
    if(smn_read(bus, dev, fn, ZEN_REPORTED_TEMP_CTRL_BASE, &raw) != 0) {
        printf("tempinfo: smn read failed\n");
        return 1;
    }
    int32_t mc = (int32_t)(raw >> ZEN_CUR_TEMP_SHIFT) * 125;
    if((raw & ZEN_CUR_TEMP_RANGE_SEL_MASK) ||
            (raw & ZEN_CUR_TEMP_TJ_SEL_MASK) == ZEN_CUR_TEMP_TJ_SEL_MASK)
        mc -= 49000;
    printf("tempinfo: bus=%02x:%02x.%x reg=%08x raw=%08x tctl=%d.%03dC\n",
            (unsigned)bus, (unsigned)dev, (unsigned)fn,
            (unsigned)ZEN_REPORTED_TEMP_CTRL_BASE, (unsigned)raw,
            mc / 1000, (mc < 0 ? -mc : mc) % 1000);
    uint32_t raw2 = 0;
    if(smn_read(bus, dev, fn, 0x00059800u, &raw2) == 0)
        printf("tempinfo: second raw=%08x\n", (unsigned)raw2);
    return 0;
}
