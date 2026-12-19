/* Read-only MT7925 PCIe register/chip-ID probe (14c3:0717). */
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#define MT_BAR_SIZE 0x200000u
#define MT_VA       0x8201600000ULL
#define MT_HIF_REMAP_L1 0x155024u
#define MT_HIF_REMAP_BASE_L1 0x130000u
#define MT_HW_CHIPID_ADDR 0x70010200u
#define MT_HW_REV_ADDR    0x70010204u
#define MT_WFSYS_RST      0xF0140u
#define MT_WFSYS_RST_B    (1u << 0)
#define MT_WFSYS_INIT_B   (1u << 4)
#define MT_CONN_ON_LPCTL  0xE0010u
#define MT_CONN_ON_MISC   0xE00F0u
#define LPCR_SET_OWN      (1u << 0)
#define LPCR_CLR_OWN      (1u << 1)
#define LPCR_OWN_SYNC     (1u << 2)
#define WF_BASE           0xD4000u
#define WF_RST            (WF_BASE + 0x100u)
#define WF_GLO_CFG        (WF_BASE + 0x208u)
#define WF_GLO_CFG_EXT0   (WF_BASE + 0x2b0u)
#define WF_RST_DTX_PTR    (WF_BASE + 0x20cu)
#define WF_RST_DRX_PTR    (WF_BASE + 0x280u)
#define WF_INT_RX_PRI     (WF_BASE + 0x298u)
#define WF_INT_TX_PRI     (WF_BASE + 0x29cu)
#define WF_PRI_DLY_CFG0   (WF_BASE + 0x2f0u)
#define WF_TX_RING_BASE   (WF_BASE + 0x300u)
#define WF_TX_RING15      (WF_TX_RING_BASE + 15u * 0x10u)
#define WF_TX_RING15_EXT  (WF_BASE + 0x63cu)
#define WF_TX_RING16_EXT  (WF_BASE + 0x640u)
#define WF_RX_RING0_EXT   (WF_BASE + 0x680u)
#define WF_DMASHDL_SW     (0xD6004u)
#define L1_REMAP         0x155024u
#define L1_BASE          0x130000u
#define L1_EXT1_ADDR     0x7C0242B4u
#define TX_RING15_DESC   256u
#define TX_RING16_DESC   128u

static volatile uint8_t *_map;
static uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t *)(_map + off);
}
static void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(_map + off) = v;
    (void)rd32(off);
}

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
        ((uint32_t)p[2] << 8) | p[3];
}
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint8_t *read_file(const char *path, uint32_t *len) {
    FILE *f = fopen(path, "rb");
    if(!f) return NULL;
    if(fseek(f, 0, SEEK_END) != 0) { fclose(f); return NULL; }
    long n = ftell(f);
    if(n <= 0 || n > 0x400000) { fclose(f); return NULL; }
    if(fseek(f, 0, SEEK_SET) != 0) { fclose(f); return NULL; }
    uint8_t *buf = (uint8_t *)malloc((size_t)n);
    if(!buf) { fclose(f); return NULL; }
    size_t got = fread(buf, 1, (size_t)n, f);
    fclose(f);
    if(got != (size_t)n) { free(buf); return NULL; }
    *len = (uint32_t)n;
    return buf;
}
static uint32_t l1_read(uint32_t addr) {
    uint32_t backup = rd32(L1_REMAP);
    uint32_t base = (addr >> 16) & 0xffffu;
    wr32(L1_REMAP, (backup & 0xffffu) | (base << 16));
    uint32_t val = rd32(L1_BASE + (addr & 0xffffu));
    wr32(L1_REMAP, backup);
    return val;
}
static void l1_write(uint32_t addr, uint32_t val) {
    uint32_t backup = rd32(L1_REMAP);
    uint32_t base = (addr >> 16) & 0xffffu;
    wr32(L1_REMAP, (backup & 0xffffu) | (base << 16));
    wr32(L1_BASE + (addr & 0xffffu), val);
    wr32(L1_REMAP, backup);
}
static int wfdma_send_test(void) {
    uint8_t *raw = (uint8_t *)dma_alloc(0x10000);
    if(!raw) {
        printf("mt7925info: wfdma dma_alloc failed\n");
        return -1;
    }
    uint64_t pa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 0xfffu;
    uint8_t *mem = raw + bump;
    uint64_t mem_pa = pa + bump;
    memset(mem, 0, 0x10000 - bump);
    uint32_t *desc = (uint32_t *)mem;
    for(uint32_t i = 0; i < TX_RING15_DESC; i++)
        desc[i * 4u + 1u] = 0x80000000u;
    uint8_t *msg = mem + 0x4000u;
    uint64_t msg_pa = mem_pa + 0x4000u;
    memset(msg, 0, 68);
    uint32_t *txd = (uint32_t *)msg;
    txd[0] = 68u | (2u << 23) | (0x20u << 25);
    txd[1] = 1u << 16;
    uint16_t *mh = (uint16_t *)(msg + 32);
    mh[0] = 36u;
    mh[1] = 0x8000u;
    msg[36] = 0x04u; /* NIC_POWER_CTRL */
    msg[37] = 0xa0u; /* MCU pkt id */
    msg[38] = 3u;    /* MCU_Q_NA */
    msg[39] = 1u;    /* seq */
    msg[64] = 1u;    /* power_mode */

    uint32_t g = rd32(WF_GLO_CFG);
    g &= ~(0x1u | 0x4u | (1u << 15) | (1u << 21) | (1u << 27) | (1u << 28));
    wr32(WF_GLO_CFG, g);
    for(int i = 0; i < 200; i++) {
        if((rd32(WF_GLO_CFG) & 0xau) == 0)
            break;
        usleep(1000);
    }
    wr32(WF_GLO_CFG_EXT0, rd32(WF_GLO_CFG_EXT0) & ~(1u << 6));
    wr32(WF_DMASHDL_SW, rd32(WF_DMASHDL_SW) | (1u << 28));
    uint32_t r = rd32(WF_RST);
    wr32(WF_RST, r & ~0x30u);
    wr32(WF_RST, (r & ~0x30u) | 0x30u);

    wr32(WF_RX_RING0_EXT, (0u << 16) | 4u);
    wr32(WF_RX_RING0_EXT + 4u, (0x40u << 16) | 4u);
    wr32(WF_RX_RING0_EXT + 8u, (0x80u << 16) | 4u);
    wr32(WF_RX_RING0_EXT + 12u, (0xc0u << 16) | 4u);
    wr32(WF_RX_RING0_EXT - 0x80u, (0x100u << 16) | 0x10u);
    wr32(WF_RX_RING0_EXT - 0x7cu, (0x200u << 16) | 0x10u);
    wr32(WF_RX_RING0_EXT - 0x78u, (0x300u << 16) | 0x10u);
    wr32(WF_RX_RING0_EXT - 0x74u, (0x400u << 16) | 0x10u);
    wr32(WF_TX_RING15_EXT, (0x500u << 16) | 4u);
    wr32(WF_TX_RING16_EXT, (0x540u << 16) | 4u);

    wr32(WF_TX_RING15 + 0x00u, (uint32_t)mem_pa);
    wr32(WF_TX_RING15 + 0x04u, TX_RING15_DESC);
    wr32(WF_TX_RING15 + 0x08u, 0u);
    wr32(WF_TX_RING15 + 0x0cu, 0u);
    wr32(WF_RST_DTX_PTR, 0xffffffffu);
    wr32(WF_RST_DRX_PTR, 0xffffffffu);
    wr32(WF_PRI_DLY_CFG0, 0u);
    l1_write(L1_EXT1_ADDR, l1_read(L1_EXT1_ADDR) | (1u << 28));
    g = rd32(WF_GLO_CFG);
    g |= 0x40000000u | 0x1000u | 0x10000000u | (3u << 4) | 0x800u |
         0x2000u | 0x8000u | 0x200000u | 0x40u | 0x1u;
    wr32(WF_GLO_CFG, g);
    wr32(WF_INT_RX_PRI, rd32(WF_INT_RX_PRI) | 0x0f00u);
    wr32(WF_INT_TX_PRI, rd32(WF_INT_TX_PRI) | 0x7f00u);
    __sync_synchronize();

    desc[0] = (uint32_t)msg_pa;
    desc[1] = (68u << 16) | (1u << 30);
    desc[2] = 0u;
    desc[3] = 0u;
    __sync_synchronize();
    wr32(WF_TX_RING15 + 0x08u, 1u);
    uint32_t dma_idx = 0;
    for(int i = 0; i < 1000; i++) {
        dma_idx = rd32(WF_TX_RING15 + 0x0cu);
        if(dma_idx != 0)
            break;
        usleep(1000);
    }
    printf("mt7925info: wfdma test pa=%08x msg=%08x glo=%08x desc_ctrl=%08x "
           "dma_idx=%u cpu_idx=%u ring_size=%u rc=%d\n",
            (unsigned)mem_pa, (unsigned)msg_pa, (unsigned)rd32(WF_GLO_CFG),
            (unsigned)desc[1], (unsigned)dma_idx,
            (unsigned)rd32(WF_TX_RING15 + 0x08u),
            (unsigned)rd32(WF_TX_RING15 + 0x04u),
            dma_idx != 0 ? 0 : -1);
    dma_free(raw);
    return dma_idx != 0 ? 0 : -1;
}
static void parse_firmware(void) {
    const char *base = "/usr/lib/firmware/mediatek/mt7925/";
    const char *pn = "WIFI_MT7925_PATCH_MCU_1_1_hdr.bin";
    const char *rn = "WIFI_RAM_CODE_MT7925_1_1.bin";
    char path[160];
    uint32_t plen = 0, rlen = 0;
    snprintf(path, sizeof(path), "%s%s", base, pn);
    uint8_t *p = read_file(path, &plen);
    snprintf(path, sizeof(path), "%s%s", base, rn);
    uint8_t *r = read_file(path, &rlen);
    if(!p || plen < 96) {
        printf("mt7925info: patch firmware missing/invalid\n");
    } else {
        uint32_t hwsw = be32(p + 20);
        uint32_t nreg = be32(p + 44);
        printf("mt7925info: patch bytes=%u hwsw=%08x build=%.16s n_region=%u\n",
                (unsigned)plen, (unsigned)hwsw, (const char *)(p + 0),
                (unsigned)nreg);
        for(uint32_t i = 0; i < nreg && i < 8; i++) {
            const uint8_t *sec = p + 96 + i * 64;
            if((uint32_t)(sec + 64 - p) > plen)
                break;
            uint32_t type = be32(sec);
            uint32_t offs = be32(sec + 4);
            uint32_t addr = be32(sec + 12);
            uint32_t len = be32(sec + 16);
            printf("mt7925info: patch sec%u type=%04x off=%u addr=%08x len=%u\n",
                    (unsigned)i, (unsigned)(type & 0xffffu),
                    (unsigned)offs, (unsigned)addr, (unsigned)len);
        }
    }
    if(!r || rlen < 36) {
        printf("mt7925info: ram firmware missing/invalid\n");
    } else {
        const uint8_t *t = r + rlen - 36;
        uint32_t nreg = t[2];
        printf("mt7925info: ram bytes=%u chip=%02x eco=%02x n_region=%u "
               "ver=%.10s build=%.15s\n",
                (unsigned)rlen, (unsigned)t[0], (unsigned)t[1],
                (unsigned)nreg, (const char *)(t + 7),
                (const char *)(t + 17));
        for(uint32_t i = 0; i < nreg && i < 8; i++) {
            const uint8_t *reg = t - (nreg - i) * 40u;
            if(reg < r || reg + 40 > r + rlen)
                break;
            printf("mt7925info: ram region%u addr=%08x len=%u feature=%02x\n",
                    (unsigned)i, (unsigned)le32(reg + 16),
                    (unsigned)le32(reg + 20), (unsigned)reg[24]);
        }
    }
    free(p); free(r);
}
int main(int argc, char **argv) {
    int found = 0;
    int do_reset = 0, do_fw = 0, do_wfdma = 0;
    for(int i = 1; i < argc; i++) {
        if(strcmp(argv[i], "-r") == 0) do_reset = 1;
        else if(strcmp(argv[i], "-f") == 0) do_fw = 1;
        else if(strcmp(argv[i], "-w") == 0) do_wfdma = 1;
    }
    if(do_wfdma)
        do_reset = 1;
    if(do_fw)
        parse_firmware();
    for(uint32_t bus = 0; bus < 256; bus++) {
        for(uint8_t dev = 0; dev < 32; dev++) {
            for(uint8_t fn = 0; fn < 8; fn++) {
                uint32_t id = x86_pci_read32((uint8_t)bus, dev, fn, 0);
                if((id & 0xffffu) == 0xffffu) {
                    if(fn == 0)
                        break;
                    continue;
                }
                if(id != 0x071714c3u)
                    continue;
                uint32_t low = x86_pci_read32((uint8_t)bus, dev, fn, 0x10);
                if(low == 0xffffffffu || (low & 1u) || (low & 6u) != 4u) {
                    printf("mt7925info: %02x:%02x.%u bad bar0=%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)low);
                    found++;
                    continue;
                }
                uint64_t bar = (low & ~0xfu) |
                    ((uint64_t)x86_pci_read32((uint8_t)bus, dev, fn, 0x14) << 32);
                uint16_t cmd = (uint16_t)x86_pci_read32((uint8_t)bus, dev, fn, 4);
                if(!(cmd & 6u))
                    x86_pci_write16((uint8_t)bus, dev, fn, 4, (uint16_t)(cmd | 6u));
                uint64_t va = MT_VA + (uint64_t)found * MT_BAR_SIZE;
                if(syscall3(SYS_MEM_MAP_NOCACHE, va, (ewokos_addr_t)bar,
                        MT_BAR_SIZE) != va) {
                    printf("mt7925info: %02x:%02x.%u map failed bar=%08x%08x\n",
                            (unsigned)bus, (unsigned)dev, (unsigned)fn,
                            (unsigned)(bar >> 32), (unsigned)bar);
                    found++;
                    continue;
                }
                _map = (volatile uint8_t *)(uintptr_t)va;
                uint32_t backup = rd32(MT_HIF_REMAP_L1);
                uint32_t base = (MT_HW_CHIPID_ADDR >> 16) & 0xffffu;
                wr32(MT_HIF_REMAP_L1, (backup & 0xffffu) | (base << 16));
                uint32_t chip = rd32(MT_HIF_REMAP_BASE_L1 +
                        (MT_HW_CHIPID_ADDR & 0xffffu));
                uint32_t rev = rd32(MT_HIF_REMAP_BASE_L1 +
                        (MT_HW_REV_ADDR & 0xffffu));
                wr32(MT_HIF_REMAP_L1, backup);
                uint32_t lp_before = rd32(MT_CONN_ON_LPCTL);
                uint32_t misc_before = rd32(MT_CONN_ON_MISC);
                uint32_t wf_before = rd32(MT_WFSYS_RST);
                int reset_rc = -1, own_rc = -1;
                uint32_t lp_after = lp_before, misc_after = misc_before;
                uint32_t wf_after = wf_before;
                if(do_reset) {
                    wr32(MT_WFSYS_RST, wf_before & ~MT_WFSYS_RST_B);
                    usleep(50000);
                    wr32(MT_WFSYS_RST, wf_before | MT_WFSYS_RST_B);
                    reset_rc = 0;
                    for(int i = 0; i < 500; i++) {
                        wf_after = rd32(MT_WFSYS_RST);
                        if(wf_after & MT_WFSYS_INIT_B)
                            break;
                        if(i == 499)
                            reset_rc = -1;
                        usleep(1000);
                    }
                    wr32(MT_CONN_ON_LPCTL, LPCR_SET_OWN);
                    own_rc = 0;
                    for(int i = 0; i < 50; i++) {
                        lp_after = rd32(MT_CONN_ON_LPCTL);
                        if((lp_after & LPCR_OWN_SYNC) == LPCR_OWN_SYNC)
                            break;
                        if(i == 49)
                            own_rc = -1;
                        usleep(1000);
                    }
                    wr32(MT_CONN_ON_LPCTL, LPCR_CLR_OWN);
                    for(int i = 0; i < 50; i++) {
                        lp_after = rd32(MT_CONN_ON_LPCTL);
                        if(!(lp_after & LPCR_OWN_SYNC))
                            break;
                        usleep(1000);
                    }
                    misc_after = rd32(MT_CONN_ON_MISC);
                }
                int wfdma_rc = -1;
                if(do_wfdma)
                    wfdma_rc = wfdma_send_test();
                printf("mt7925info: %02x:%02x.%u rev=%02x bar0=%08x%08x "
                       "remap=%08x chip=%08x revreg=%08x asic=%08x "
                       "lpctl=%08x->%08x misc=%08x->%08x wfsys=%08x->%08x "
                       "reset_rc=%d own_rc=%d wfdma_rc=%d\n",
                        (unsigned)bus, (unsigned)dev, (unsigned)fn,
                        (unsigned)(x86_pci_read32((uint8_t)bus, dev, fn, 8) & 0xffu),
                        (unsigned)(bar >> 32), (unsigned)bar,
                        (unsigned)backup, (unsigned)chip, (unsigned)rev,
                        (unsigned)((chip << 16) | (rev & 0xffu)),
                        (unsigned)lp_before, (unsigned)lp_after,
                        (unsigned)misc_before, (unsigned)misc_after,
                        (unsigned)wf_before, (unsigned)wf_after,
                        reset_rc, own_rc, wfdma_rc);
                found++;
            }
        }
    }
    if(!found) {
        printf("mt7925info: no 14c3:0717 MT7925 found\n");
        return 1;
    }
    return 0;
}
