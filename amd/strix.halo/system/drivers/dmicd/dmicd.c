/* ACP PDM DMIC capture service exposing the /dev/sound0 capture protocol. */
#include <bsp/x86_pio.h>
#include <bsp/x86_pci_walk.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void dmic_zero(uint8_t *dst, uint32_t bytes) {
#if defined(__x86_64__)
    if (bytes >= 16) {
        void *p = dst;
        uint64_t n = bytes >> 4;
        __asm__ __volatile__(
            "pxor %%xmm0, %%xmm0\n\t"
            "1:\n\t"
            "movdqu %%xmm0, (%0)\n\t"
            "add $16, %0\n\t"
            "dec %1\n\t"
            "jnz 1b\n\t"
            : "+r"(p), "+r"(n)
            :: "xmm0", "memory");
        uint32_t tail = bytes & 15u;
        if (tail)
            memset((uint8_t *)p, 0, tail);
        return;
    }
#endif
    memset(dst, 0, bytes);
}

#define ACP_BAR_VA   0x8200D20000ULL
#define ACP_BAR_SIZE 0x40000u
#define RING_SIZE    0x9600u
#define ACP7X_DMIC_WINDOW 0x04C00000u
#define ACP_PTE_SCRATCH   0x00010000u
#define ACP_DMIC_PTE_VAL  0x00006000u
#define ACP_SRAM_PTE      0x03800000u
#define CAP_SNAPSHOT_SIZE 2048u
#define CTRL_PCM_DEV_HW 0xF0
#define CTRL_PCM_DEV_PREPARE 0xF2
#define CTRL_PCM_BUF_AVAIL 0xF3
#define CTRL_PCM_CAP_START 0xF4
#define CTRL_PCM_CAP_STOP 0xF5
#define CTRL_PCM_CAP_SNAPSHOT 0xF6
#define CTRL_PCM_DEV_STATS 0x100

#define SMN_INDEX 0x60
#define SMN_DATA  0x64
#define ACP_SMN_CLK_DFS 0x0006c1a4u
#define ACP_SMN_CLK_DIV 0x19u

static volatile uint8_t *_r;
static uint8_t *_ring;
static ewokos_addr_t _ring_pa;
static uint8_t _rev;
static int _ready;
static int _running;
static uint64_t _produced;
static uint64_t _consumed;

static uint16_t pci16(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t off) {
    return (uint16_t)(x86_pci_read32(bus, dev, fn, off) >> ((off & 2) * 8));
}
static int pci_prepare(uint8_t bus, uint8_t dev, uint8_t fn) {
    uint32_t cmd = x86_pci_read32(bus, dev, fn, 4);
    x86_pci_write16(bus, dev, fn, 4, (uint16_t)(cmd | 0x0406u));
    if(!(pci16(bus, dev, fn, 6) & 0x10u))
        return 0;
    uint8_t cap = (uint8_t)x86_pci_read32(bus, dev, fn, 0x34);
    for(uint32_t n = 0; cap && n < 48; n++) {
        uint32_t e = x86_pci_read32(bus, dev, fn, cap);
        if((e & 0xffu) == 1u) {
            uint16_t pm = pci16(bus, dev, fn, (uint8_t)(cap + 4));
            x86_pci_write16(bus, dev, fn, (uint8_t)(cap + 4),
                    (uint16_t)(pm & ~3u));
            usleep(10000);
            return 0;
        }
        cap = (uint8_t)(e >> 8);
    }
    return 0;
}
typedef struct { uint64_t *bar; } acp_pci_ctx_t;

static int acp_pci_match(const x86_pci_dev_t* d, void* p) {
    if(d->vendor != 0x1022u || d->device != 0x15e2u)
        return 0;
    acp_pci_ctx_t* c = (acp_pci_ctx_t*)p;
    _rev = (uint8_t)(x86_pci_read32(d->bus, d->dev, d->fn, 8) & 0xffu);
    pci_prepare(d->bus, d->dev, d->fn);
    *c->bar = x86_pci_read32(d->bus, d->dev, d->fn, 0x10) & ~0xfu;
    return 1;
}

static int find_acp(uint64_t *bar) {
    acp_pci_ctx_t c;
    c.bar = bar;
    return x86_pci_walk(acp_pci_match, &c) == 1 ? 0 : -1;
}
static uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t *)(_r + off);
}
static int smn_read(uint32_t addr, uint32_t *val) {
    x86_pci_write32(0, 0, 0, SMN_INDEX, addr);
    uint32_t v = x86_pci_read32(0, 0, 0, SMN_DATA);
    if(v == 0xffffffffu)
        return -1;
    *val = v;
    return 0;
}
static int smn_write(uint32_t addr, uint32_t val) {
    x86_pci_write32(0, 0, 0, SMN_INDEX, addr);
    x86_pci_write32(0, 0, 0, SMN_DATA, val);
    return 0;
}
static void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(_r + off) = v;
}
static int wait_reg(uint32_t off, uint32_t mask, uint32_t val) {
    for(int i = 0; i < 1000; i++) {
        if((rd32(off) & mask) == val)
            return 0;
        usleep(100);
    }
    return -1;
}
static int acp_init(void) {
    uint32_t st = rd32(0x1028);
    if(st != 0) {
        if((st & 3u) != 1u)
            wr32(0x1024, 0xffffffffu);
        if(wait_reg(0x1028, 0xffffffffu, 0) != 0)
            return -1;
    }
    wr32(0x1004, 1);
    wr32(0x1000, 1);
    if(wait_reg(0x1000, 0x00010001u, 0x00010001u) != 0)
        return -1;
    wr32(0x1000, 0);
    if(wait_reg(0x1000, 0xffffffffu, 0) != 0)
        return -1;
    wr32(0x1014, 0);
    return 0;
}
static void config_pte(uint64_t ring_pa, uint32_t size) {
    uint32_t pages = (size + 4095u) / 4096u;
    for(uint32_t i = 0; i < pages; i++) {
        uint64_t pa = ring_pa + (uint64_t)i * 4096u;
        uint32_t off = ACP_PTE_SCRATCH + ACP_DMIC_PTE_VAL + i * 8u;
        wr32(off, (uint32_t)pa);
        wr32(off + 4u, (uint32_t)(pa >> 32) | 0x80000000u);
    }
    wr32(0x0c04u, (ACP_SRAM_PTE + 0x0000u) | 0x80000000u);
    wr32(0x0c00u, 2);
    wr32(0x0c0cu, (ACP_SRAM_PTE + 0x4000u) | 0x80000000u);
    wr32(0x0c08u, 2);
    wr32(0x0c24u, ACP_SRAM_PTE | 0x80000000u);
    wr32(0x0c20u, 2);
    wr32(0x0c40u, 1);
}
static int dmic_init(void) {
    uint64_t bar = 0;
    if(find_acp(&bar) != 0)
        return -1;
    if(syscall3(SYS_MEM_MAP_NOCACHE, ACP_BAR_VA, (ewokos_addr_t)bar,
            ACP_BAR_SIZE) != ACP_BAR_VA)
        return -1;
    _r = (volatile uint8_t *)(uintptr_t)ACP_BAR_VA;
    if(_rev < 0x70u || _rev > 0x72u || acp_init() != 0)
        return -1;
    smn_write(ACP_SMN_CLK_DFS, ACP_SMN_CLK_DIV);
    uint32_t clk = 0;
    smn_read(ACP_SMN_CLK_DFS, &clk);
    uint8_t *raw = (uint8_t *)dma_alloc(0x20000);
    if(raw == NULL)
        return -1;
    ewokos_addr_t pa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 4095u;
    _ring = raw + bump;
    _ring_pa = pa + bump;
    dmic_zero(_ring, RING_SIZE);
    config_pte(_ring_pa, RING_SIZE);
    _ready = 1;
    slog("dmicd: ready bar=%08x%08x rev=%02x ring=%08x size=%u clk=%08x\n",
            (unsigned)(bar >> 32), (unsigned)bar, (unsigned)_rev,
            (unsigned)_ring_pa, RING_SIZE, (unsigned)clk);
    return 0;
}
static int dmic_start(void) {
    if(!_ready)
        return -1;
    wr32(0x2c04, 0);
    wr32(0x2c08, 0);
    if(acp_init() != 0) {
        slog("dmicd: acp reinit failed\n");
        return -1;
    }
    dmic_zero(_ring, RING_SIZE);
    config_pte(_ring_pa, RING_SIZE);
    wr32(0x2c60, 7);
    wr32(0x2c5c, rd32(0x2c5c) | 0x18u);
    wr32(0x2c28, 0);
    wr32(0x2c2c, 2);
    wr32(0x2c0c, ACP7X_DMIC_WINDOW);
    wr32(0x2c10, RING_SIZE);
    wr32(0x2c20, RING_SIZE / 5u);
    wr32(0x0c40u, 1);
    __sync_synchronize();
    wr32(0x2c04, 1);
    wr32(0x2c08, 1);
    if(wait_reg(0x2c08, 2u, 2u) != 0) {
        slog("dmicd: dma enable timeout\n");
        return -1;
    }
    for(int i = 0; i < 2000; i++) {
        if(rd32(0x2c1c) != 0)
            break;
        usleep(50);
    }
    _produced = RING_SIZE;
    _consumed = 0;
    _running = 1;
    slog("dmicd: capture start lin=%08x lnk=%08x rb=%08x\n",
            (unsigned)rd32(0x2c1c), (unsigned)rd32(0x2c14),
            (unsigned)rd32(0x2c0c));
    return 0;
}
static void dmic_stop(void) {
    if(!_ready)
        return;
    wr32(0x2c04, 0);
    wr32(0x2c08, 0);
    _running = 0;
    slog("dmicd: capture stop\n");
}
/* ACP PDM silence is 0x80000000; convert unsigned midpoint to signed 16-bit. */
static void convert_s16(uint8_t *out, uint32_t off, uint32_t bytes) {
    uint32_t samples = bytes / 2u;
    uint32_t pos = off % RING_SIZE;
    uint32_t done = 0;
    if ((pos & 3u) == 0) {
        while (done < samples) {
            uint32_t run = (RING_SIZE - pos) / 4u;
            if (run > samples - done)
                run = samples - done;
            uint32_t i = 0;
#if defined(__x86_64__)
            if (run >= 4u) {
                static const uint32_t bias[4] __attribute__((aligned(16))) =
                        { 32768u, 32768u, 32768u, 32768u };
                const void *b = bias;
                if (run >= 8u) {
                    const void *s = _ring + pos;
                    void *d = out + done * 2u;
                    uint64_t n = run >> 3;
                    __asm__ __volatile__(
                        "movdqa (%3), %%xmm4\n\t"
                        "1:\n\t"
                        "movdqu (%0), %%xmm0\n\t"
                        "movdqu 16(%0), %%xmm1\n\t"
                        "psrld $16, %%xmm0\n\t"
                        "psrld $16, %%xmm1\n\t"
                        "psubd %%xmm4, %%xmm0\n\t"
                        "psubd %%xmm4, %%xmm1\n\t"
                        "packssdw %%xmm0, %%xmm0\n\t"
                        "packssdw %%xmm1, %%xmm1\n\t"
                        "movq %%xmm0, (%1)\n\t"
                        "movq %%xmm1, 8(%1)\n\t"
                        "add $32, %0\n\t"
                        "add $16, %1\n\t"
                        "dec %2\n\t"
                        "jnz 1b\n\t"
                        : "+r"(s), "+r"(d), "+r"(n)
                        : "r"(b)
                        : "xmm0", "xmm1", "xmm4", "memory");
                    i = run & ~7u;
                }
                if (run - i >= 4u) {
                    const void *s = _ring + pos + i * 4u;
                    void *d = out + (done + i) * 2u;
                    uint64_t n = 1;
                    __asm__ __volatile__(
                        "movdqa (%3), %%xmm1\n\t"
                        "movdqu (%0), %%xmm0\n\t"
                        "psrld $16, %%xmm0\n\t"
                        "psubd %%xmm1, %%xmm0\n\t"
                        "packssdw %%xmm0, %%xmm0\n\t"
                        "movq %%xmm0, (%1)\n\t"
                        : "+r"(s), "+r"(d), "+r"(n)
                        : "r"(b)
                        : "xmm0", "xmm1", "memory");
                    i += 4u;
                }
            }
#endif
            const volatile uint32_t *src =
                    (const volatile uint32_t *)(_ring + pos + i * 4u);
            for (uint32_t j = 0; j < run - i; ++j) {
                uint32_t w = src[j];
                uint16_t s = (uint16_t)((w ^ 0x80000000u) >> 16);
                memcpy(out + (done + i + j) * 2u, &s, 2);
            }
            done += run;
            pos = 0;
        }
        return;
    }
    for (uint32_t i = 0; i < samples; i++) {
        uint32_t p = (off + i * 4u) % RING_SIZE;
        uint32_t w;
        memcpy(&w, _ring + p, 4);
        int16_t s = (int16_t)((w ^ 0x80000000u) >> 16);
        memcpy(out + i * 2u, &s, 2);
    }
}
static int dmic_snapshot(proto_t *out) {
    uint8_t tmp[CAP_SNAPSHOT_SIZE];
    convert_s16(tmp, RING_SIZE - CAP_SNAPSHOT_SIZE, CAP_SNAPSHOT_SIZE);
    PF->init(out)->addi(out, _running);
    PF->addi(out, (int32_t)(_running ? rd32(0x2c1c) : 0));
    PF->add(out, tmp, (int32_t)CAP_SNAPSHOT_SIZE);
    return 0;
}
static int dmic_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;
    if(size <= 0 || !_running)
        return VFS_ERR_RETRY;
    if(_consumed >= _produced)
        return VFS_ERR_RETRY;
    uint64_t avail = _produced - _consumed;
    int n = size < (int)avail ? size : (int)avail;
    uint32_t off = (uint32_t)(_consumed % RING_SIZE);
    convert_s16((uint8_t *)buf, off, (uint32_t)n);
    _consumed += (uint64_t)n;
    return n;
}
static int dmic_dev_cntl(vdevice_t *dev, int from_pid, int cmd,
        proto_t *in, proto_t *out, void *p) {
    (void)dev; (void)from_pid; (void)in; (void)p;
    if(cmd == CTRL_PCM_DEV_HW || cmd == CTRL_PCM_DEV_PREPARE) {
        PF->init(out)->addi(out, 0);
        return 0;
    }
    if(cmd == CTRL_PCM_BUF_AVAIL) {
        PF->init(out)->addi(out, 4096);
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_START) {
        PF->init(out)->addi(out, dmic_start());
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_STOP) {
        dmic_stop();
        PF->init(out)->addi(out, 0);
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_SNAPSHOT) {
        dmic_snapshot(out);
        return 0;
    }
    if(cmd == CTRL_PCM_DEV_STATS) {
        PF->init(out)->addi(out, _running);
        PF->addi(out, (int32_t)_produced);
        PF->addi(out, (int32_t)_consumed);
        PF->addi(out, (int32_t)(_ready ? rd32(0x2c1c) : 0));
        return 0;
    }
    return -1;
}
int main(int argc, char **argv) {
    const char *mnt = argc > 1 ? argv[1] : "/dev/dmic0";
    if(dmic_init() != 0) {
        slog("dmicd: init failed\n");
        return 1;
    }
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.desc[0] = 'd'; dev.desc[1] = 'm'; dev.desc[2] = 'i';
    dev.desc[3] = 'c'; dev.desc[4] = 'd'; dev.desc[5] = 0;
    dev.read = dmic_read;
    dev.dev_cntl = dmic_dev_cntl;
    device_run(&dev, mnt, FS_TYPE_CHAR, 0444, false);
    return 0;
}
