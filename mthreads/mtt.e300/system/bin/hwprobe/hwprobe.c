#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <bsp/e300_emmc.h>
#include <bsp/bsp_nvme.h>
#include <bsp/bsp_i2c.h>
#include <bsp/bsp_pca9555.h>
#include <bsp/bsp_qspi.h>
#include <bsp/bsp_gpio.h>
#include <bsp/bsp_gpu.h>

#define SDHCI_BASE_OFF 0x738200u
#define XHCI_CONFIG 0x38u
#define REG32(off) get32(_mmio_base + (off))
#define REG16(off) (*(volatile uint16_t*)(_mmio_base + (off)))
#define WREG32(off, v) put32(_mmio_base + (off), (v))
#define WREG16(off, v) (*(volatile uint16_t*)(_mmio_base + (off)) = (v))


static void probe_gpu(void) {
    const char* fw = "/etc/firmware/mthreads/mtfw-gen2_1.bin";
    int r = bsp_gpu_init(fw);
    const bsp_gpu_diag_t* d = bsp_gpu_diag();
    printf("GPU init=%d stage=%u err=%d fwsize=%u\n",
            r, d->stage, d->err, d->fw_size);
    printf("GPU regs=%08x %08x %08x %08x daa=%08x misc=%08x\n",
            d->cfg_regs[0], d->cfg_regs[1], d->cfg_regs[2], d->cfg_regs[3],
            d->daa_reg, d->misc_reg);
    printf("GPU dma fwif=%llx init=%llx core=%llx item=%llx\n",
            (unsigned long long)d->fwif_pa,
            (unsigned long long)d->init_pa,
            (unsigned long long)d->coremem_pa,
            (unsigned long long)d->item_pa);
    printf("GPU mtext=%llx pt=%llx fwva=%08x mmu=%08x/%08x\n",
            (unsigned long long)d->mtext_pa,
            (unsigned long long)d->mmu_pt_pa,
            d->fw_meta_addr, d->mmu_root_lo, d->mmu_root_hi);
    printf("GPU fwstatus=%08x bootstage=%08x\n", d->fw_status, d->boot_stage);
    if (r != 0)
        return;
    int n = bsp_gpu_submit_nop(1000);
    d = bsp_gpu_diag();
    printf("GPU nop rc=%d respval=%u token=%llx rd=%u wr=%u\n", n,
            d->resp_value, (unsigned long long)d->resp_token,
            d->resp_rd_idx, d->resp_wr_idx);
    if (n == 0) {
        int g = bsp_gpu_submit_gpu_nop(1000);
        d = bsp_gpu_diag();
        printf("GPU gpu_nop rc=%d respval=%u token=%llx rd=%u wr=%u\n", g,
                d->resp_value, (unsigned long long)d->resp_token,
                d->resp_rd_idx, d->resp_wr_idx);
    }
}

static void dump_mmio(void) {
    printf("GEM NCR=%08x NCFGR=%08x NSR=%08x DMACFG=%08x\n",
            REG32(0x734000), REG32(0x734004), REG32(0x734008), REG32(0x734010));
    printf("GEM RBQP=%08x TBQP=%08x SA1B=%08x SA1T=%08x\n",
            REG32(0x734018), REG32(0x73401c), REG32(0x734088), REG32(0x73408c));
    printf("GPU cfg:");
    for (uint32_t i = 0; i < 8; i++)
        printf(" %08x", REG32(0x800000 + i * 4));
    printf("\nGPU daa=%08x misc=%08x\n", REG32(0x900000), REG32(0x904000));
}

static void dump_sdhci(void) {
    printf("SDHCI PRESENT=%08x HC1=%02x PWR=%02x CLK=%04x CAPS=%08x/%08x INT=%08x ERR=%04x\n",
            REG32(SDHCI_BASE_OFF + 0x24),
            *(volatile uint8_t*)(_mmio_base + SDHCI_BASE_OFF + 0x28),
            *(volatile uint8_t*)(_mmio_base + SDHCI_BASE_OFF + 0x29),
            *(volatile uint16_t*)(_mmio_base + SDHCI_BASE_OFF + 0x2c),
            REG32(SDHCI_BASE_OFF + 0x40), REG32(SDHCI_BASE_OFF + 0x44),
            REG32(SDHCI_BASE_OFF + 0x30),
            *(volatile uint16_t*)(_mmio_base + SDHCI_BASE_OFF + 0x32));
    int rr = e300_emmc_init();
    printf("EMMC init=%d sectors=%llu stage=%d int=%08x err=%04x\n", rr,
            (unsigned long long)e300_emmc_sector_count(),
            e300_emmc_last_stage(), e300_emmc_last_int(),
            e300_emmc_last_err());
    if (rr == 0) {
        static uint8_t blk[512];
        memset(blk, 0xaa, sizeof(blk));
        int r = e300_emmc_read_sector(0, blk);
        printf("EMMC read0 rc=%d b0=%02x b1=%02x b510=%02x b511=%02x\n",
                r, blk[0], blk[1], blk[510], blk[511]);
    }
}

static void scan_ecam(const char* tag, uint64_t pa, uint64_t va, uint32_t size) {
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)va,
            (ewokos_addr_t)pa, (ewokos_addr_t)size);
    printf("ECAM %s pa=%llx maperr=%llx\n", tag,
            (unsigned long long)pa, (unsigned long long)r);
    if (r != (ewokos_addr_t)va)
        return;
    volatile uint32_t* base = (volatile uint32_t*)(uintptr_t)va;
    int n = 0;
    for (uint32_t bus = 0; bus < 64 && n < 16; bus++) {
        for (uint32_t dev = 0; dev < 32 && n < 16; dev++) {
            volatile uint32_t* c = base + ((bus << 20) | (dev << 15)) / 4;
            uint32_t id = c[0];
            if (id == 0xffffffffu || id == 0)
                continue;
            printf("  %s bus%u dev%u id=%04x:%04x class=%08x",
                    tag, bus, dev, id & 0xffff, id >> 16, c[2]);
            printf(" cmd=%04x bar0=%08x/%08x\n",
                    c[1] & 0xffff, c[4], c[5]);
            n++;
        }
    }
    if (n == 0)
        printf("  %s no devices\n", tag);
}



static void test_nvme(void) {
    int r = bsp_nvme_init();
    printf("NVME init=%d stage=%d cc=%08x csts=%08x blocks=%llu bs=%u caps=%x\n",
            r, bsp_nvme_last_init_stage(), bsp_nvme_last_cc(),
            bsp_nvme_last_csts(),
            (unsigned long long)bsp_nvme_get_block_count(),
            bsp_nvme_get_block_size(), bsp_nvme_caps());
    if (r != 0)
        return;
    uint8_t buf[512];
    memset(buf, 0xcc, sizeof(buf));
    int n = bsp_nvme_read(1, buf, 1);
    printf("NVME lba1 rc=%d sig=%.8s\n", n, (const char*)buf);
    n = bsp_nvme_read(2, buf, 1);
    printf("NVME lba2 rc=%d type0=%02x first=%02x%02x%02x%02x%02x%02x%02x%02x\n",
            n, buf[0], buf[32], buf[33], buf[34], buf[35],
            buf[36], buf[37], buf[38], buf[39]);
    n = bsp_nvme_read(0x800 + 2, buf, 1);
    printf("NVME lba802 rc=%d sig=%02x%02x b0=%02x\n",
            n, buf[56], buf[57], buf[0]);
}


static void bench_storage(void) {
    static uint8_t sector[512];
    int r = e300_emmc_init();
    printf("BENCH emmc init=%d bus=%d hs=%d adma=%d sectors=%llu\n", r, e300_emmc_bus_width(), e300_emmc_high_speed(), e300_emmc_adma(),
            (unsigned long long)e300_emmc_sector_count());
    if (r == 0) {
        const int n = 2048;
        uint64_t t0 = kernel_tic_ms(0);
        int rc = 0;
        for (int i = 0; i < n; i++) {
            if (e300_emmc_read_sector(i, sector) != 512) {
                rc = i + 1;
                break;
            }
        }
        uint64_t ms = kernel_tic_ms(0) - t0;
        if (ms == 0)
            ms = 1;
        printf("BENCH emmc 1sector 1MB rc=%d ms=%llu KB/s=%llu\n", rc,
                (unsigned long long)ms,
                (unsigned long long)((uint64_t)n * 512u * 1000u / 1024u / ms));
        uint8_t* eb = (uint8_t*)malloc(512u * 1024u);
        if (eb != NULL) {
            uint64_t mt0 = kernel_tic_ms(0);
            int mrc = 0;
            for (int k = 0; k < 4; k++) {
                if (e300_emmc_read_sectors(k * 1024, eb, 1024) != 0) {
                    mrc = k + 1;
                    break;
                }
            }
            uint64_t mms = kernel_tic_ms(0) - mt0;
            if (mms == 0)
                mms = 1;
            printf("BENCH emmc multi 2MB rc=%d ms=%llu KB/s=%llu\n", mrc,
                    (unsigned long long)mms,
                    (unsigned long long)(2048u * 1000u / mms));
            free(eb);
        }
    }

    r = bsp_nvme_init();
    printf("BENCH nvme init=%d blocks=%llu\n", r,
            (unsigned long long)bsp_nvme_get_block_count());
    if (r != 0)
        return;
    const uint32_t total = 64u * 1024u * 1024u;
    uint8_t* buf = (uint8_t*)malloc(512u * 1024u);
    if (buf == NULL) {
        printf("BENCH nvme malloc failed\n");
        return;
    }
    const uint32_t sizes[2] = {64u * 1024u, 512u * 1024u};
    for (int k = 0; k < 2; k++) {
        uint32_t chunk = sizes[k];
        uint32_t blocks = chunk / 512u;
        uint64_t t0 = kernel_tic_ms(0);
        int rc = 0;
        for (uint32_t done = 0; done < total; done += chunk) {
            uint64_t lba = 0x800u + done / 512u;
            if (bsp_nvme_read(lba, buf, blocks) != (int32_t)blocks) {
                rc = 1;
                break;
            }
        }
        uint64_t ms = kernel_tic_ms(0) - t0;
        if (ms == 0)
            ms = 1;
        printf("BENCH nvme chunk=%uKB 64MB rc=%d ms=%llu KB/s=%llu\n",
                chunk / 1024u, rc, (unsigned long long)ms,
                (unsigned long long)((uint64_t)total / 1024u * 1000u / ms));
    }
    free(buf);
}


static void probe_xhci(void) {
    ewokos_addr_t eva = 0x64000000ULL;
    ewokos_addr_t ephys = 0x3c000000ULL;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, eva, ephys, 0x04000000u);
    if (r != eva) {
        printf("XHCI ecam map fail\n");
        return;
    }
    volatile uint32_t* ecam = (volatile uint32_t*)(uintptr_t)eva;
    uint32_t bus = 1;
    volatile uint32_t* c = ecam + ((bus << 20)) / 4;
    uint32_t id = c[0];
    uint32_t bar = c[4] & ~0xfu;
    printf("XHCI id=%04x:%04x cmd=%04x bar0=%08x\n",
            id & 0xffff, id >> 16, c[1] & 0xffff, bar);
    if ((id & 0xffff) != 0x1912 || bar == 0)
        return;
    ewokos_addr_t bva = 0x6a000000ULL;
    r = syscall3(SYS_MEM_MAP, bva, (ewokos_addr_t)bar, 0x10000u);
    printf("XHCI bar map=%llx\n", (unsigned long long)r);
    if (r != bva)
        return;
    volatile uint32_t* x = (volatile uint32_t*)(uintptr_t)bva;
    uint32_t cap = x[0];
    uint32_t caplen = cap & 0xff;
    uint32_t ver = cap >> 16;
    uint32_t hcs1 = x[1];
    uint32_t hcs2 = x[2];
    uint32_t hcc1 = x[4];
    uint32_t dboff = x[5];
    uint32_t rtsoff = x[6];
    uint32_t ports = hcs1 >> 24;
    uint32_t slots = hcs1 & 0xff;
    printf("XHCI ver=%04x caplen=%u hcs1=%08x ports=%u slots=%u hcs2=%08x hcc1=%08x ac64=%u csz=%u dboff=%x rtsoff=%x\n",
            ver, caplen, hcs1, ports, slots, hcs2, hcc1,
            hcc1 & 1u, (hcc1 >> 2) & 1u, dboff, rtsoff);
    volatile uint32_t* op = (volatile uint32_t*)((uintptr_t)bva + caplen);
    printf("XHCI usbcmd=%08x usbsts=%08x pagesize=%08x config=%08x\n",
            op[0], op[1], op[2], op[XHCI_CONFIG / 4]);
    for (uint32_t p = 1; p <= ports && p <= 8; p++) {
        uint32_t ps = *(volatile uint32_t*)((uintptr_t)op + 0x400u + (p - 1) * 0x10u);
        printf("XHCI port%u=%08x ccs=%u ped=%u speed=%u pp=%u\n",
                p, ps, ps & 1u, (ps >> 1) & 1u, (ps >> 10) & 0xfu,
                (ps >> 9) & 1u);
    }
}


static void probe_i2c(void) {
    static const struct { const char* name; uint32_t base; uint8_t addr; } buses[] = {
        {"i2c7", 0x70a000u, 0x24},
        {"i2c6", 0x709000u, 0x3a},
        {"i2c5", 0x708000u, 0x1c},
        {"i2c11", 0x70e000u, 0x2c},
    };
    for (unsigned i = 0; i < sizeof(buses) / sizeof(buses[0]); i++) {
        if (bsp_i2c_init(buses[i].base) != 0) {
            printf("I2C %s init fail\n", buses[i].name);
            continue;
        }
        int pr = bsp_i2c_probe(buses[i].addr);
        printf("I2C %s base=%x addr=%02x probe=%d\n",
                buses[i].name, buses[i].base, buses[i].addr, pr);
        if (pr == 0) {
            uint8_t regs[8] = {0};
            uint8_t w = 0;
            int rr = bsp_i2c_write_read(buses[i].addr, &w, 1, regs, 6);
            printf("I2C %s rd0-5 rc=%d data=%02x %02x %02x %02x %02x %02x\n",
                    buses[i].name, rr, regs[0], regs[1], regs[2],
                    regs[3], regs[4], regs[5]);
        }
    }
    bsp_i2c_init(0x70a000u);
    uint8_t cfg[2] = {0};
    uint8_t reg = 6;
    int rr = bsp_i2c_write_read(0x24, &reg, 1, cfg, 2);
    printf("I2C pca9555 cfg rc=%d data=%02x %02x\n", rr, cfg[0], cfg[1]);
    int pi = bsp_pca9555_init();
    printf("PCA9555 init=%d\n", pi);
    if (pi == 0) {
        uint8_t r[8] = {0};
        int rr2 = 0;
        for (uint8_t i = 0; i < 8; i++) {
            if (bsp_pca9555_read_reg(i, &r[i]) != 0)
                rr2 = i + 1;
        }
        printf("PCA9555 regs rc=%d data=%02x %02x %02x %02x %02x %02x %02x %02x\n",
                rr2, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
        uint8_t chk = 0;
        int wr = bsp_pca9555_write_reg(6, r[6]);
        int vr = bsp_pca9555_read_reg(6, &chk);
        printf("PCA9555 write-same cfg wr=%d vr=%d before=%02x after=%02x\n",
                wr, vr, r[6], chk);
        uint64_t it0 = kernel_tic_ms(0);
        int brc = 0;
        uint8_t bv = 0;
        for (int k = 0; k < 1000; k++) {
            if (bsp_pca9555_read_reg(6, &bv) != 0) {
                brc = k + 1;
                break;
            }
        }
        uint64_t ims = kernel_tic_ms(0) - it0;
        if (ims == 0)
            ims = 1;
        printf("PCA9555 bench 1000 reads rc=%d ms=%llu us_per_read=%llu\n",
                brc, (unsigned long long)ims,
                (unsigned long long)(ims * 1000u / 1000u));
    }
    uint8_t absent = 0;
    int ar = bsp_i2c_probe(0x50);
    (void)absent;
    printf("I2C absent-0x50 probe=%d\n", ar);
}


struct gem_probe_regs {
    uint32_t ncr, ncfgr, nsr, sa1b, sa1t;
};

static int gem_mdio_probe(volatile uint8_t* g, uint32_t phy, uint32_t reg,
        uint16_t* out) {
    uint32_t nsr;
    for (uint32_t i = 0; i < 1000; i++) {
        nsr = get32((ewokos_addr_t)(uintptr_t)(g + 0x08));
        if (nsr & (1u << 2))
            break;
        if (i == 999)
            return -1;
    }
    uint32_t man = (1u << 30) | (2u << 28) | ((phy & 0x1fu) << 23) |
            ((reg & 0x1fu) << 18) | (2u << 16);
    put32((ewokos_addr_t)(uintptr_t)(g + 0x34), man);
    for (uint32_t i = 0; i < 1000; i++) {
        nsr = get32((ewokos_addr_t)(uintptr_t)(g + 0x08));
        if (nsr & (1u << 2))
            break;
        if (i == 999)
            return -1;
    }
    *out = (uint16_t)(get32((ewokos_addr_t)(uintptr_t)(g + 0x34)) & 0xffffu);
    return 0;
}

static void probe_eth(void) {
    static const struct { const char* name; uint32_t off; } macs[] = {
        {"gem0", 0x734000u}, {"gem1", 0x736000u},
    };
    for (unsigned m = 0; m < 2; m++) {
        volatile uint8_t* g = (volatile uint8_t*)(uintptr_t)(_mmio_base + macs[m].off);
        uint32_t ncr = get32((ewokos_addr_t)(uintptr_t)(g + 0x00));
        uint32_t ncfgr = get32((ewokos_addr_t)(uintptr_t)(g + 0x04));
        uint32_t nsr = get32((ewokos_addr_t)(uintptr_t)(g + 0x08));
        uint32_t sa1b = get32((ewokos_addr_t)(uintptr_t)(g + 0x88));
        uint32_t sa1t = get32((ewokos_addr_t)(uintptr_t)(g + 0x8c));
        printf("ETH %s ncr=%08x ncfgr=%08x nsr=%08x mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                macs[m].name, ncr, ncfgr, nsr,
                sa1b & 0xff, (sa1b >> 8) & 0xff, (sa1b >> 16) & 0xff,
                (sa1b >> 24) & 0xff, sa1t & 0xff, (sa1t >> 8) & 0xff);
        for (uint32_t p = 0; p < 5; p++) {
            uint16_t bmsr = 0, id1 = 0, id2 = 0;
            int r1 = gem_mdio_probe(g, p, 1, &bmsr);
            int r2 = gem_mdio_probe(g, p, 2, &id1);
            int r3 = gem_mdio_probe(g, p, 3, &id2);
            if (r1 == 0 && r2 == 0 && r3 == 0 &&
                    (bmsr != 0xffff || id1 != 0xffff))
                printf("ETH %s phy%u bmsr=%04x id=%04x:%04x\n",
                        macs[m].name, p, bmsr, id1, id2);
        }
    }
}


static void probe_qspi_flash(void) {
    int ir = bsp_qspi_init();
    uint8_t id[3] = {0};
    int ir2 = bsp_qspi_read_id(id);
    printf("QSPI bsp init=%d idrc=%d id=%02x %02x %02x\n",
            ir, ir2, id[0], id[1], id[2]);
    uint8_t buf[64] = {0};
    int rr = bsp_qspi_read(0x6a0000u, buf, 64);
    printf("QSPI bsp read6a0000 rc=%d:", rr);
    for (int i = 0; i < 32; i++)
        printf(" %02x", buf[i]);
    printf("\nQSPI bsp tail:");
    uint8_t tb[13] = {0};
    int tr = bsp_qspi_read(0x6a0000u + 32u, tb, 13);
    printf(" rc=%d:", tr);
    for (int i = 0; i < 13; i++)
        printf(" %02x", tb[i]);
    printf("\n");
}

static void probe_gpio(void) {
    bsp_gpio_init();
    int pins[2] = { 6, 93 };
    for (int i = 0; i < 2; i++) {
        int n = pins[i];
        uint8_t v0 = bsp_gpio_read(n);
        bsp_gpio_config(n, 1);   /* output, latch set below to current level */
        bsp_gpio_write(n, v0);
        uint8_t v1 = bsp_gpio_read(n);
        bsp_gpio_config(n, 0);   /* restore input */
        uint8_t v2 = bsp_gpio_read(n);
        printf("GPIO pin%d in=%u out-same=%u restored=%u\n", n, v0, v1, v2);
    }
}

int main(int argc, char** argv) {
    _mmio_base = mmio_map();
    if (argc > 1 && strcmp(argv[1], "bench") == 0) {
        bench_storage();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "usbprobe") == 0) {
        probe_xhci();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "i2cprobe") == 0) {
        probe_i2c();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "ethprobe") == 0) {
        probe_eth();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "qspitest") == 0) {
        probe_qspi_flash();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "gpioprobe") == 0) {
        probe_gpio();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "gpuprobe") == 0) {
        probe_gpu();
        return 0;
    }
    printf("\nhwprobe: mmio=%llx\n", (unsigned long long)_mmio_base);
    dump_mmio();
    dump_sdhci();
    scan_ecam("pcie1", 0x34000000ULL, 0x62000000ULL, 0x04000000u);
    scan_ecam("pcie3", 0x3c000000ULL, 0x64000000ULL, 0x04000000u);
    test_nvme();
    return 0;
}
