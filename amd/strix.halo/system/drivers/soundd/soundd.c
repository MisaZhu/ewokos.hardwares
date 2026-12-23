/* Polled HDA PCM playback daemon exposing the EwokOS /dev/sound0 protocol. */
#include <bsp/x86_pio.h>
#include <bsp/x86_pci_walk.h>
#include <bsp/bsp_amdgpu.h>
#include <bsp/bsp_cs35l41.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/interrupt.h>
#include <x86_msix.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>

#define HDA_BAR_SIZE 0x4000u

static void sound_copy(uint8_t *dst, const uint8_t *src, uint32_t bytes) {
#if defined(__x86_64__)
    if (bytes >= 16) {
        const void *s = src;
        void *d = dst;
        uint64_t n = bytes >> 4;
        __asm__ __volatile__(
            "1:\n\t"
            "movdqu (%0), %%xmm0\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "add $16, %0\n\t"
            "add $16, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(s), "+r"(d), "+r"(n)
            :: "xmm0", "memory");
        uint32_t tail = bytes & 15u;
        if (tail)
            memcpy((uint8_t *)d, (const uint8_t *)s, tail);
        return;
    }
#endif
    memcpy(dst, src, bytes);
}

static void sound_zero(uint8_t *dst, uint32_t bytes) {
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
#define HDA_VA_ALC 0x8200D00000ULL
#define HDA_VA_HDMI 0x8200D10000ULL
#define HDA_GCAP 0x00
#define HDA_GCTL 0x08
#define HDA_STATESTS 0x0e
#define HDA_INTCTL 0x20
#define HDA_INTSTS 0x24
#define HDA_IC 0x60
#define HDA_IR 0x64
#define HDA_IRS 0x68
#define HDA_GCTL_CRST 0x1u
#define HDA_IRS_BUSY 0x1u
#define HDA_IRS_VALID 0x2u

#define RING_SIZE 0x10000u
#define BDL_ENTRIES 16u
#define BDL_CHUNK 0x1000u

#define CTRL_PCM_DEV_HW 0xF0
#define CTRL_PCM_DEV_PREPARE 0xF2
#define CTRL_PCM_BUF_AVAIL 0xF3
#define CTRL_PCM_CAP_START 0xF4
#define CTRL_PCM_CAP_STOP 0xF5
#define CTRL_PCM_CAP_SNAPSHOT 0xF6
#define CTRL_PCM_DEV_STATS 0x100
#define CAP_SNAPSHOT_SIZE 2048u

#define DCN_HW_ID 271u
#define DCN_EP1_IDX 0x038cu
#define DCN_EP1_DATA 0x038du
#define DCN_AZ_CHANNEL_SPEAKER 0x0025u
#define DCN_AZ_AUDIO_DESCRIPTOR0 0x0028u
#define DCN_AZ_SINK_INFO0 0x003au
#define DCN_AZ_HOT_PLUG_CONTROL 0x0054u
#define DCN_DCCG_AUDIO_DTO_SOURCE 0x00abu
#define DCN_DCCG_AUDIO_DTO0_PHASE 0x00acu
#define DCN_DCCG_AUDIO_DTO0_MODULE 0x00adu
#define DCN_AFMT1_BASE 0x2197u
#define DCN_DIG1_BASE 0x21b7u

struct pcm_config {
    int bit_depth;
    int rate;
    int channels;
    int period_size;
    int period_count;
    int start_threshold;
    int stop_threshold;
};

static volatile uint8_t *_regs;
static int _hdmi;
static ewokos_addr_t _hda_va;
static uint8_t *_ring;
static ewokos_addr_t _ring_pa;
static ewokos_addr_t _bdl_pa;
static uint8_t *_cap_bdl;
static ewokos_addr_t _cap_bdl_pa;
static uint8_t *_cap_ring;
static ewokos_addr_t _cap_ring_pa;
static uint32_t _sd_base;
static uint32_t _stream_tag;
static uint32_t _cap_sd_base;
static uint32_t _cap_tag;
static int _hw_ok;
static int _running;
static int _cap_running;
static int _prepared;
static int _codec_ready;
static uint16_t _codec_fmt;
static int _cap_codec_ready;
static uint16_t _cap_codec_fmt;
static struct pcm_config _cfg;
static uint16_t _fmt;
static uint64_t _written;
static uint32_t _ring_dirty;
static int _ring_clean;
static uint64_t _consumed;
static uint64_t _cap_written;
static uint32_t _cap_dirty;
static int _cap_clean;
static uint64_t _cap_read;
static uint32_t _cap_last_lpib;
static uint32_t _last_lpib;
static uint8_t *_corb_raw;
static uint8_t *_corb_buf;
static uint8_t *_rirb_buf;
static uint64_t _corb_pa;
static uint32_t _corb_wp;
static uint32_t _corb_rp;
static uint32_t _rirb_wp;
static int _corb_ok;
static uint8_t _pci_bus, _pci_dev, _pci_fn;
static int _irq_ok;
static uint32_t _irq_vector;
static volatile uint32_t _irq_count;
static x86_msix_request_t _irq_req;
static interrupt_handler_t _irq_handler;

static uint8_t rd8(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint8_t *)(uintptr_t)(r + off);
}
static void wr8(volatile uint8_t *r, uint32_t off, uint8_t v) {
    *(volatile uint8_t *)(uintptr_t)(r + off) = v;
}
static uint16_t rd16(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint16_t *)(uintptr_t)(r + off);
}
static uint32_t rd32(volatile uint8_t *r, uint32_t off) {
    return *(volatile uint32_t *)(uintptr_t)(r + off);
}
static void wr16(volatile uint8_t *r, uint32_t off, uint16_t v) {
    *(volatile uint16_t *)(uintptr_t)(r + off) = v;
}
static void wr32(volatile uint8_t *r, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(uintptr_t)(r + off) = v;
}

typedef struct {
    uint16_t vendor;
    uint16_t device;
    uint8_t *ob;
    uint8_t *od;
    uint8_t *of;
    uint64_t *bar;
} hda_pci_ctx_t;

static int hda_pci_match(const x86_pci_dev_t* d, void* p) {
    hda_pci_ctx_t* c = (hda_pci_ctx_t*)p;
    if(d->vendor != c->vendor || d->device != c->device)
        return 0;
    uint32_t cmd = x86_pci_read32(d->bus, d->dev, d->fn, 4);
    x86_pci_write16(d->bus, d->dev, d->fn, 4, (uint16_t)(cmd | 0x0406u));
    uint32_t lo = x86_pci_read32(d->bus, d->dev, d->fn, 0x10);
    if(lo & 1u)
        return -1;
    *c->ob = d->bus;
    *c->od = d->dev;
    *c->of = d->fn;
    *c->bar = lo & ~0xfu;
    return 2;
}

static int pci_find_hda(uint16_t vendor, uint16_t device,
        uint8_t *ob, uint8_t *od, uint8_t *of, uint64_t *bar) {
    hda_pci_ctx_t c;
    c.vendor = vendor;
    c.device = device;
    c.ob = ob;
    c.od = od;
    c.of = of;
    c.bar = bar;
    return x86_pci_walk(hda_pci_match, &c) == 2 ? 0 : -1;
}
static int hda_reset(volatile uint8_t *r) {
    uint32_t g = rd32(r, HDA_GCTL);
    wr32(r, HDA_GCTL, g & ~HDA_GCTL_CRST);
    for(int i = 0; i < 1000; i++) {
        if(!(rd32(r, HDA_GCTL) & HDA_GCTL_CRST))
            break;
        usleep(100);
    }
    usleep(1000);
    g = rd32(r, HDA_GCTL);
    wr32(r, HDA_GCTL, g | HDA_GCTL_CRST);
    for(int i = 0; i < 1000; i++) {
        g = rd32(r, HDA_GCTL);
        if(g & HDA_GCTL_CRST) {
            usleep(1000);
            return 0;
        }
        usleep(100);
    }
    return -1;
}

static int hda_pio_cmd(volatile uint8_t *r, uint32_t cmd, uint32_t *resp) {
    uint16_t s = 0;
    int ready = 0;
    for(int i = 0; i < 1000; i++) {
        s = rd16(r, HDA_IRS);
        if(!(s & HDA_IRS_BUSY)) {
            ready = 1;
            break;
        }
        usleep(100);
    }
    if(!ready)
        return -1;
    wr16(r, HDA_IRS, (uint16_t)(s | HDA_IRS_VALID));
    wr32(r, HDA_IC, cmd);
    s = rd16(r, HDA_IRS);
    wr16(r, HDA_IRS, (uint16_t)(s | HDA_IRS_BUSY));
    for(int i = 0; i < 1000; i++) {
        s = rd16(r, HDA_IRS);
        if(s & HDA_IRS_VALID) {
            *resp = rd32(r, HDA_IR);
            return 0;
        }
        usleep(100);
    }
    return -1;
}

static int hda_corb_init(void) {
    _corb_ok = 0;
    if(_corb_raw == NULL) {
        _corb_raw = (uint8_t *)dma_alloc(0x4000);
        if(_corb_raw == NULL)
            return -1;
        ewokos_addr_t pa = dma_phy_addr((ewokos_addr_t)_corb_raw);
        uint32_t bump = (uint32_t)(0u - (uint32_t)pa) & 0x7fu;
        _corb_buf = _corb_raw + bump;
        _corb_pa = pa + bump;
        _rirb_buf = _corb_buf + 2048u;
    }
    sound_zero(_corb_buf, 4096);
    _corb_wp = 0;
    _corb_rp = 0;
    _rirb_wp = 0;
    wr8(_regs, 0x4c, 0);
    wr8(_regs, 0x5c, 0);
    wr32(_regs, 0x40, (uint32_t)_corb_pa);
    wr32(_regs, 0x44, (uint32_t)(_corb_pa >> 32));
    wr8(_regs, 0x4e, 0x02);
    wr16(_regs, 0x48, 0);
    wr16(_regs, 0x4a, 0x8000);
    for(int i = 0; i < 100; i++) {
        if(rd16(_regs, 0x4a) & 0x8000)
            break;
        usleep(10);
    }
    wr16(_regs, 0x4a, 0);
    for(int i = 0; i < 100; i++) {
        if(rd16(_regs, 0x4a) == 0)
            break;
        usleep(10);
    }
    wr8(_regs, 0x4c, 0x02);
    wr32(_regs, 0x50, (uint32_t)(_corb_pa + 2048u));
    wr32(_regs, 0x54, (uint32_t)((_corb_pa + 2048u) >> 32));
    wr8(_regs, 0x5e, 0x02);
    wr16(_regs, 0x58, 0x8000);
    wr16(_regs, 0x5a, 1);
    wr8(_regs, 0x5d, 0x05);
    wr8(_regs, 0x5c, 0x03);
    wr32(_regs, 0x08, rd32(_regs, 0x08) | 0x100u);
    _corb_ok = 1;
    return 0;
}

static int hda_corb_cmd(uint32_t cmd, uint32_t *resp) {
    if(!_corb_ok)
        return -1;
    uint32_t wp = (_corb_wp + 1u) & 0xffu;
    ((volatile uint32_t *)(uintptr_t)_corb_buf)[wp] = cmd;
    wr16(_regs, 0x48, (uint16_t)wp);
    _corb_wp = wp;
    uint16_t rwp = (uint16_t)_rirb_wp;
    for(int i = 0; i < 1000; i++) {
        rwp = rd16(_regs, 0x58);
        if(rwp != (uint16_t)_rirb_wp)
            break;
        usleep(100);
    }
    if(rwp == (uint16_t)_rirb_wp)
        return -1;
    _rirb_wp = rwp;
    volatile uint32_t *rb = (volatile uint32_t *)(uintptr_t)_rirb_buf;
    while(_corb_rp != (uint32_t)rwp) {
        _corb_rp = (_corb_rp + 1u) & 0xffu;
        *resp = rb[_corb_rp * 2u];
    }
    return 0;
}

static uint32_t hda_verb(uint16_t verb, uint8_t node, uint8_t parm) {
    uint32_t resp = 0xffffffffu;
    uint32_t cmd = ((uint32_t)node << 20) |
            ((uint32_t)verb << 8) | parm;
    if(_corb_ok) {
        if(hda_corb_cmd(cmd, &resp) != 0)
            return 0xffffffffu;
        return resp;
    }
    if(hda_pio_cmd(_regs, cmd, &resp) != 0)
        return 0xffffffffu;
    return resp;
}

static uint32_t hda_parm(uint8_t node, uint8_t parm) {
    return hda_verb(0x0f00u, node, parm);
}

static uint32_t hda_verb16(uint16_t verb, uint8_t node, uint16_t parm) {
    uint32_t resp = 0xffffffffu;
    uint32_t cmd = ((uint32_t)node << 20) | ((uint32_t)verb << 8) | parm;
    if(_corb_ok) {
        if(hda_corb_cmd(cmd, &resp) != 0)
            return 0xffffffffu;
        return resp;
    }
    if(hda_pio_cmd(_regs, cmd, &resp) != 0)
        return 0xffffffffu;
    return resp;
}

static int hda_rate_bits(int rate) {
    switch(rate) {
    case 8000: return 0x0500;
    case 11025: return 0x4300;
    case 16000: return 0x0200;
    case 22050: return 0x4100;
    case 32000: return 0x0a00;
    case 44100: return 0x4000;
    case 48000: return 0x0000;
    case 88200: return 0x4800;
    case 96000: return 0x0800;
    default: return -1;
    }
}

static void fill_bdl(uint8_t *bdl, ewokos_addr_t ring_pa) {
    sound_zero(bdl, 256);
    for(uint32_t i = 0; i < BDL_ENTRIES; i++) {
        uint8_t *e = bdl + i * 16u;
        ewokos_addr_t a = ring_pa + i * BDL_CHUNK;
        e[0] = (uint8_t)a; e[1] = (uint8_t)(a >> 8);
        e[2] = (uint8_t)(a >> 16); e[3] = (uint8_t)(a >> 24);
        e[4] = (uint8_t)(a >> 32); e[5] = (uint8_t)(a >> 40);
        e[6] = (uint8_t)(a >> 48); e[7] = (uint8_t)(a >> 56);
        e[8] = (uint8_t)BDL_CHUNK; e[9] = (uint8_t)(BDL_CHUNK >> 8);
        e[10] = (uint8_t)(BDL_CHUNK >> 16);
        e[11] = (uint8_t)(BDL_CHUNK >> 24);
    }
}

static void hda_irq_handler(uint32_t interrupt, ewokos_addr_t data) {
    (void)interrupt; (void)data;
    if(_regs == NULL)
        return;
    uint32_t sts = rd32(_regs, HDA_INTSTS);
    if(sts)
        wr32(_regs, HDA_INTSTS, sts);
    uint8_t rb = rd8(_regs, 0x5d);
    if(rb)
        wr8(_regs, 0x5d, rb);
    _irq_count++;
}

static void hda_irq_setup(void) {
    if(_irq_ok || _regs == NULL)
        return;
    memset(&_irq_req, 0, sizeof(_irq_req));
    _irq_req.devid = (uint16_t)(((uint16_t)_pci_bus << 8) |
            ((uint16_t)_pci_dev << 3) | _pci_fn);
    _irq_req.entry = 0;
    if(syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_MSIX_ALLOC,
            (ewokos_addr_t)&_irq_req, sizeof(_irq_req)) != 0) {
        slog("soundd: %s msi alloc failed devid=%04x\n",
                _hdmi ? "hdmi" : "alc", (unsigned)_irq_req.devid);
        return;
    }
    _irq_handler.handler = hda_irq_handler;
    _irq_handler.data = (ewokos_addr_t)&_irq_count;
    if(sys_interrupt_setup(_irq_req.vector, &_irq_handler) != 0) {
        slog("soundd: %s irq register failed vec=%u\n",
                _hdmi ? "hdmi" : "alc", (unsigned)_irq_req.vector);
        (void)syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_MSIX_RELEASE,
                (ewokos_addr_t)&_irq_req, sizeof(_irq_req));
        return;
    }
    if(syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_MSIX_ARM,
            (ewokos_addr_t)&_irq_req, sizeof(_irq_req)) != 0) {
        slog("soundd: %s irq arm failed vec=%u\n",
                _hdmi ? "hdmi" : "alc", (unsigned)_irq_req.vector);
        sys_interrupt_setup(_irq_req.vector, NULL);
        (void)syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_MSIX_RELEASE,
                (ewokos_addr_t)&_irq_req, sizeof(_irq_req));
        return;
    }
    wr32(_regs, HDA_INTSTS, 0xffffffffu);
    wr8(_regs, 0x5d, 0xffu);
    wr32(_regs, HDA_INTCTL, 0xc0000000u);
    _irq_vector = _irq_req.vector;
    _irq_count = 0;
    _irq_ok = 1;
    slog("soundd: %s msi irq vector=%u devid=%04x intctl=%08x intsts=%08x "
         "rirbctl=%02x rirbsts=%02x pci=%08x/%08x/%08x/%08x\n",
            _hdmi ? "hdmi" : "alc", (unsigned)_irq_vector,
            (unsigned)_irq_req.devid, (unsigned)rd32(_regs, HDA_INTCTL),
            (unsigned)rd32(_regs, HDA_INTSTS), (unsigned)rd8(_regs, 0x5c),
            (unsigned)rd8(_regs, 0x5d),
            (unsigned)x86_pci_read32(_pci_bus, _pci_dev, _pci_fn, 0xa0),
            (unsigned)x86_pci_read32(_pci_bus, _pci_dev, _pci_fn, 0xa4),
            (unsigned)x86_pci_read32(_pci_bus, _pci_dev, _pci_fn, 0xa8),
            (unsigned)x86_pci_read32(_pci_bus, _pci_dev, _pci_fn, 0xac));
}

static int hda_hw_init(void) {
    if(_hw_ok)
        return 0;
    uint8_t bus = 0, dev = 0, fn = 0;
    uint64_t bar = 0;
    uint16_t pci_vendor = _hdmi ? 0x1002u : 0x1022u;
    uint16_t pci_device = _hdmi ? 0x1640u : 0x15e3u;
    uint32_t codec_id = _hdmi ? 0x1002aa01u : 0x10ec0245u;
    _hda_va = _hdmi ? HDA_VA_HDMI : HDA_VA_ALC;
    if(_regs == NULL) {
        if(pci_find_hda(pci_vendor, pci_device, &bus, &dev, &fn, &bar) != 0)
            return -1;
        _pci_bus = bus; _pci_dev = dev; _pci_fn = fn;
        if(syscall3(SYS_MEM_MAP_NOCACHE, _hda_va, (ewokos_addr_t)bar,
                HDA_BAR_SIZE) != _hda_va)
            return -1;
        _regs = (volatile uint8_t *)(uintptr_t)_hda_va;
    }
    int ready = 0;
    for(int attempt = 0; attempt < 100; attempt++) {
        if(hda_reset(_regs) == 0) {
            wr32(_regs, HDA_INTCTL, 0);
            wr32(_regs, HDA_INTSTS, 0xffffffffu);
            hda_corb_init();
            if(hda_parm(0, 0x00) == codec_id) {
                ready = 1;
                break;
            }
        }
        usleep(2000);
    }
    if(!ready) {
        slog("soundd: hda init failed\n");
        return -1;
    }
    uint8_t *raw = (uint8_t *)dma_alloc(0x24000);
    if(raw == NULL)
        return -1;
    ewokos_addr_t rpa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)rpa) & 4095u;
    uint8_t *bdl = raw + bump;
    ewokos_addr_t bdl_pa = rpa + bump;
    _bdl_pa = bdl_pa;
    _ring = bdl + 0x1000;
    _ring_pa = bdl_pa + 0x1000;
    _cap_bdl = _ring + RING_SIZE;
    _cap_bdl_pa = _ring_pa + RING_SIZE;
    _cap_ring = _cap_bdl + 0x1000;
    _cap_ring_pa = _cap_bdl_pa + 0x1000;
    fill_bdl(bdl, _ring_pa);
    fill_bdl(_cap_bdl, _cap_ring_pa);
    uint32_t gcap = rd16(_regs, HDA_GCAP);
    uint32_t in_streams = (gcap >> 8) & 0x0fu;
    _cap_tag = 1u;
    _cap_sd_base = 0x80u;
    _stream_tag = in_streams + 1u;
    _sd_base = 0x80u + in_streams * 0x20u;
    wr32(_regs, _sd_base + 0x18u, (uint32_t)bdl_pa);
    wr32(_regs, _sd_base + 0x1cu, (uint32_t)(bdl_pa >> 32));
    if(!_hdmi) {
        wr32(_regs, _cap_sd_base + 0x18u, (uint32_t)_cap_bdl_pa);
        wr32(_regs, _cap_sd_base + 0x1cu, (uint32_t)(_cap_bdl_pa >> 32));
    }
    slog("soundd: hw %s gcap=%04x in=%u sd=%x tag=%u bdl=%08x corb=%d\n",
            _hdmi ? "hdmi" : "alc", (unsigned)gcap,
            (unsigned)in_streams, (unsigned)_sd_base,
            (unsigned)_stream_tag, (unsigned)(uint32_t)bdl_pa, _corb_ok);
    _hw_ok = 1;
    hda_irq_setup();
    return 0;
}

static void update_pos(void) {
    if(!_running)
        return;
    uint32_t lpib = rd32(_regs, _sd_base + 0x04u) & (RING_SIZE - 1u);
    if(lpib < _last_lpib)
        _consumed += RING_SIZE - _last_lpib + lpib;
    else
        _consumed += lpib - _last_lpib;
    _last_lpib = lpib;
    if(_written < _consumed)
        _written = _consumed;
}

static void update_cap_pos(void) {
    if(!_cap_running)
        return;
    uint32_t lpib = rd32(_regs, _cap_sd_base + 0x04u) & (RING_SIZE - 1u);
    if(lpib < _cap_last_lpib)
        _cap_written += RING_SIZE - _cap_last_lpib + lpib;
    else
        _cap_written += lpib - _cap_last_lpib;
    _cap_last_lpib = lpib;
}

static int ring_free(void) {
    update_pos();
    uint64_t used = _written - _consumed;
    if(used >= RING_SIZE)
        return 0;
    return (int)(RING_SIZE - used);
}

static uint32_t _dcn_db;
static uint32_t _dcn_dccg;
static int _dcn_ready;

static int dcn_hdmi_audio_init(void) {
    void *disc;
    int32_t sz;
    bsp_amdgpu_ip_t dce;
    if(_dcn_ready)
        return 0;
    _dcn_ready = -1;
    if(bsp_amdgpu_init() != 0)
        return -1;
    disc = malloc(BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if(disc == NULL)
        return -1;
    sz = bsp_amdgpu_read_discovery(disc, BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if(sz > 0 && bsp_amdgpu_discovery_ip(disc, (uint32_t)sz, 0,
            DCN_HW_ID, 0, &dce) == 0 && dce.base_count >= 3) {
        _dcn_dccg = bsp_amdgpu_ip_reg_base(&dce, 1);
        _dcn_db = bsp_amdgpu_ip_reg_base(&dce, 2);
        _dcn_ready = 1;
    }
    free(disc);
    return _dcn_ready == 1 ? 0 : -1;
}

static int dcn_ddc_read_edid(uint32_t db, uint32_t line, uint8_t *buf,
        uint32_t len, uint32_t base) {
    uint32_t speed = db + 0x1ea2u + line * 2u;
    uint32_t setup = speed + 1u;
    uint32_t ctrl = db + 0x1e98u;
    uint32_t arb = db + 0x1e99u;
    uint32_t swst = db + 0x1e9bu;
    uint32_t t0 = db + 0x1eaeu;
    uint32_t t1 = db + 0x1eafu;
    uint32_t data = db + 0x1eb2u;
    uint32_t v = bsp_amdgpu_rreg(arb);
    uint32_t st = (v >> 2) & 3u;
    if(st == 2u)
        return -1;
    bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
    bsp_amdgpu_wreg(setup, 0x03000048u);
    bsp_amdgpu_wreg(speed, 0x00780202u);
    if(st != 1u) {
        bsp_amdgpu_wreg(arb, v | (1u << 20));
        for(int i = 0; i < 100; i++) {
            v = bsp_amdgpu_rreg(arb);
            if(((v >> 2) & 3u) == 1u)
                break;
            usleep(1000);
        }
        if(((v >> 2) & 3u) != 1u)
            return -1;
    }
    int rc = 0;
    uint32_t off = 0;
    while(off < len) {
        uint32_t slice = len - off;
        if(slice > 16)
            slice = 16;
        bsp_amdgpu_wreg(t0, 0x00011100u);
        bsp_amdgpu_wreg(t1, (slice << 16) | 0x00003101u);
        bsp_amdgpu_wreg(data, 0x8000a000u);
        bsp_amdgpu_wreg(data, ((base + off) & 0xffu) << 8);
        bsp_amdgpu_wreg(data, 0x0000a100u);
        bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
        bsp_amdgpu_wreg(ctrl, (1u << 20) | (line << 8) | 1u);
        int done = 0;
        uint32_t stv = 0;
        for(int i = 0; i < 200; i++) {
            stv = bsp_amdgpu_rreg(swst);
            if((stv & 3u) != 1u) {
                done = 1;
                break;
            }
            usleep(1000);
        }
        int ok = done && !(stv & ((1u << 8) | (1u << 5) | (1u << 4))) &&
                (stv & (1u << 2));
        if(!ok) {
            rc = -1;
            break;
        }
        bsp_amdgpu_wreg(data, 0x80030001u);
        for(uint32_t i = 0; i < slice; i++) {
            uint32_t d = bsp_amdgpu_rreg(data);
            buf[off + i] = (uint8_t)((d >> 8) & 0xffu);
        }
        off += slice;
    }
    bsp_amdgpu_wreg(ctrl, (line << 8) | (1u << 3));
    bsp_amdgpu_wreg(arb, bsp_amdgpu_rreg(arb) | (1u << 21));
    return rc;
}

static void dcn_az_write(uint32_t db, uint32_t reg, uint32_t val) {
    bsp_amdgpu_wreg(db + DCN_EP1_IDX, reg);
    bsp_amdgpu_wreg(db + DCN_EP1_DATA, val);
}

static uint32_t dcn_az_read(uint32_t db, uint32_t reg) {
    bsp_amdgpu_wreg(db + DCN_EP1_IDX, reg);
    return bsp_amdgpu_rreg(db + DCN_EP1_DATA);
}

struct dcn_audio_clock {
    uint32_t pclk10;
    uint32_t n32, cts32, n44, cts44, n48, cts48;
};

static int dcn_audio_clock_info(uint32_t pclk10, struct dcn_audio_clock *c) {
    static const uint32_t table[16][7] = {
        {2517, 4576, 28125, 7007, 31250, 6864, 28125},
        {2518, 4576, 28125, 7007, 31250, 6864, 28125},
        {2520, 4096, 25200, 6272, 28000, 6144, 25200},
        {2700, 4096, 27000, 6272, 30000, 6144, 27000},
        {2702, 4096, 27027, 6272, 30030, 6144, 27027},
        {2703, 4096, 27027, 6272, 30030, 6144, 27027},
        {5400, 4096, 54000, 6272, 60000, 6144, 54000},
        {5405, 4096, 54054, 6272, 60060, 6144, 54054},
        {7417, 11648, 210937, 17836, 234375, 11648, 140625},
        {7425, 4096, 74250, 6272, 82500, 6144, 74250},
        {14835, 11648, 421875, 8918, 234375, 5824, 140625},
        {14850, 4096, 148500, 6272, 165000, 6144, 148500},
        {29670, 5824, 421875, 4459, 234375, 5824, 281250},
        {29700, 3072, 222750, 4704, 247500, 5120, 247500},
        {59340, 5824, 843750, 8918, 937500, 5824, 562500},
        {59400, 3072, 445500, 9408, 990000, 6144, 594000},
    };
    if(pclk10 == 0)
        return -1;
    c->pclk10 = pclk10;
    for(uint32_t i = 0; i < 16; i++) {
        if(table[i][0] == pclk10) {
            c->n32 = table[i][1];
            c->cts32 = table[i][2];
            c->n44 = table[i][3];
            c->cts44 = table[i][4];
            c->n48 = table[i][5];
            c->cts48 = table[i][6];
            return 0;
        }
    }
    c->cts32 = c->cts44 = c->cts48 = pclk10 * 10u;
    c->n32 = 4096u;
    c->n44 = 6272u;
    c->n48 = 6144u;
    return 0;
}

static void dcn_hdmi_audio_setup(void) {
    uint32_t db, dccg, r, v;
    uint8_t edid[128];
    uint32_t pclk10 = 0;
    int edid_ok = 0;
    struct dcn_audio_clock c;
    if(dcn_hdmi_audio_init() != 0) {
        slog("soundd: dcn hdmi audio init failed\n");
        return;
    }
    db = _dcn_db;
    dccg = _dcn_dccg;
    if(dcn_ddc_read_edid(db, 1, edid, sizeof(edid), 0) == 0) {
        uint32_t sum = 0;
        for(uint32_t i = 0; i < sizeof(edid); i++)
            sum += edid[i];
        if(edid[0] == 0 && edid[1] == 0xff && edid[2] == 0xff &&
                edid[3] == 0xff && edid[4] == 0xff && edid[5] == 0xff &&
                edid[6] == 0xff && edid[7] == 0 && (sum & 0xffu) == 0) {
            edid_ok = 1;
            for(uint32_t o = 54; o + 18 <= 126; o += 18) {
                uint32_t p = edid[o] | ((uint32_t)edid[o + 1] << 8);
                if(p != 0 && p != 0x0101u) {
                    pclk10 = p;
                    break;
                }
            }
        }
    }
    if(dcn_audio_clock_info(pclk10, &c) != 0) {
        uint32_t fallback = (bsp_amdgpu_rreg(db + 0x21dau) >> 12) & 0xfffffu;
        if(fallback != 0)
            pclk10 = fallback / 10u;
        if(dcn_audio_clock_info(pclk10, &c) != 0) {
            slog("soundd: dcn hdmi audio no pixel clock edid\n");
            return;
        }
        slog("soundd: dcn hdmi audio using acr pclk=%u0kHz\n",
                (unsigned)pclk10);
    }

    /* DCCG audio wall clock: DTO0 from OTG0 pixel clock -> 24MHz. */
    bsp_amdgpu_wreg(dccg + DCN_DCCG_AUDIO_DTO_SOURCE, 0);
    bsp_amdgpu_wreg(dccg + DCN_DCCG_AUDIO_DTO0_PHASE, 240000u);
    bsp_amdgpu_wreg(dccg + DCN_DCCG_AUDIO_DTO0_MODULE, pclk10 * 100u);
    bsp_amdgpu_wreg(db + 0x0061u, 0);
    bsp_amdgpu_wreg(db + 0x0062u, 0);

    /* Azalia endpoint 1 (HDMI codec): speaker/HDMI connection + LPCM descriptor. */
    v = dcn_az_read(db, DCN_AZ_HOT_PLUG_CONTROL);
    dcn_az_write(db, DCN_AZ_HOT_PLUG_CONTROL, v | 1u);
    v = dcn_az_read(db, DCN_AZ_CHANNEL_SPEAKER);
    v = (v & ~0x7fu) | 0x01u;
    v &= ~0x00020000u;
    v |= 0x00010000u;
    v &= ~(1u << 18);
    dcn_az_write(db, DCN_AZ_CHANNEL_SPEAKER, v);
    dcn_az_write(db, DCN_AZ_AUDIO_DESCRIPTOR0, 0x7f077f01u);
    for(uint32_t i = 1; i < 14; i++)
        dcn_az_write(db, DCN_AZ_AUDIO_DESCRIPTOR0 + i, 0);
    if(edid_ok) {
        uint32_t mfg = (uint32_t)edid[8] | ((uint32_t)edid[9] << 8);
        uint32_t product = (uint32_t)edid[10] | ((uint32_t)edid[11] << 8);
        dcn_az_write(db, DCN_AZ_SINK_INFO0, (product << 16) | mfg);
    }
    v = dcn_az_read(db, DCN_AZ_HOT_PLUG_CONTROL);
    v |= 0x80000000u;
    v &= ~1u;
    dcn_az_write(db, DCN_AZ_HOT_PLUG_CONTROL, v);

    /* AFMT1 / DIG1 HDMI audio packetizer and ACR. */
    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x14u); /* AFMT_MEM_PWR */
    v |= 1u;
    v &= ~0x30u;
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x14u, v);
    v = bsp_amdgpu_rreg(db + 0x21deu); /* DIG1_AFMT_CNTL */
    v |= 1u;
    bsp_amdgpu_wreg(db + 0x21deu, v);

    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x02u); /* AUDIO_PACKET_CONTROL2 */
    v &= ~(0xff00u | 1u | (1u << 28));
    v |= (0x03u << 8);
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x02u, v);

    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x05u); /* AFMT_60958_0 */
    v &= ~((0xfu << 20) | (3u << 28));
    v |= (1u << 20);
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x05u, v);
    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x06u); /* AFMT_60958_1 */
    v = (v & ~(0xfu << 20)) | (2u << 20);
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x06u, v);
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x0cu, 0x00876543u); /* 60958_2 */

    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x12u); /* AUDIO_SRC_CONTROL */
    v = (v & ~7u) | 1u;
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x12u, v);
    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x0fu); /* AUDIO_PACKET_CONTROL */
    v |= 0x04000801u;
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x0fu, v);
    v = bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x10u); /* INFOFRAME_CONTROL0 */
    bsp_amdgpu_wreg(db + DCN_AFMT1_BASE + 0x10u, v | 0x80u);

    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x0bu); /* HDMI_CONTROL */
    v |= (1u << 3);
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x0bu, v);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x0fu); /* HDMI_VBI_PACKET_CONTROL */
    v &= ~(1u << 12);
    v |= 0x31u;
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x0fu, v);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x10u); /* HDMI_INFOFRAME_CONTROL0 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x10u, v | 0x10u);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x11u); /* HDMI_INFOFRAME_CONTROL1 */
    v = (v & ~0x3f00u) | (2u << 8);
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x11u, v);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x15u); /* HDMI_GC */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x15u, v & ~1u);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x0du); /* HDMI_AUDIO_PACKET_CONTROL */
    v = (v & ~0x30u) | 0x10u;
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x0du, v);
    v = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x0eu); /* HDMI_ACR_PACKET_CONTROL */
    v &= ~(0x30u | 0x100u | 0x70000u | 0x80000000u);
    v |= (1u << 12) | (1u << 16);
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x0eu, v);

    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x1fu); /* ACR_32_0 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x1fu,
            (r & 0xfffu) | ((c.cts32 & 0xfffffu) << 12));
    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x20u); /* ACR_32_1 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x20u,
            (r & ~0xfffffu) | (c.n32 & 0xfffffu));
    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x21u); /* ACR_44_0 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x21u,
            (r & 0xfffu) | ((c.cts44 & 0xfffffu) << 12));
    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x22u); /* ACR_44_1 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x22u,
            (r & ~0xfffffu) | (c.n44 & 0xfffffu));
    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x23u); /* ACR_48_0 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x23u,
            (r & 0xfffu) | ((c.cts48 & 0xfffffu) << 12));
    r = bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x24u); /* ACR_48_1 */
    bsp_amdgpu_wreg(db + DCN_DIG1_BASE + 0x24u,
            (r & ~0xfffffu) | (c.n48 & 0xfffffu));
    __sync_synchronize();
    slog("soundd: dcn hdmi audio db=%x dccg=%x pclk10=%u "
         "cts=%u/%u/%u n=%u/%u/%u acr48=%08x hdmic=%08x "
         "afmt_ctl=%08x afmt_clk=%08x az25=%08x az28=%08x az54=%08x "
         "dto_src=%08x dto_mod=%08x\n",
            (unsigned)db, (unsigned)dccg, (unsigned)pclk10,
            (unsigned)c.cts32, (unsigned)c.cts44, (unsigned)c.cts48,
            (unsigned)c.n32, (unsigned)c.n44, (unsigned)c.n48,
            (unsigned)bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x23u),
            (unsigned)bsp_amdgpu_rreg(db + DCN_DIG1_BASE + 0x0bu),
            (unsigned)bsp_amdgpu_rreg(db + DCN_AFMT1_BASE + 0x0fu),
            (unsigned)bsp_amdgpu_rreg(db + 0x21deu),
            (unsigned)dcn_az_read(db, DCN_AZ_CHANNEL_SPEAKER),
            (unsigned)dcn_az_read(db, DCN_AZ_AUDIO_DESCRIPTOR0),
            (unsigned)dcn_az_read(db, DCN_AZ_HOT_PLUG_CONTROL),
            (unsigned)bsp_amdgpu_rreg(dccg + DCN_DCCG_AUDIO_DTO_SOURCE),
            (unsigned)bsp_amdgpu_rreg(dccg + DCN_DCCG_AUDIO_DTO0_MODULE));
}

static int configure_codec(void) {
    if(hda_verb(0x0705u, 0x01, 0) == 0xffffffffu)
        return -1;
    if(_hdmi) {
        hda_verb(0x0705u, 0x02, 0);
        hda_verb(0x0705u, 0x03, 0);
        hda_verb(0x0707u, 0x03, 0x40);
        hda_verb16(0x0200u, 0x02, _fmt);
        hda_verb(0x0706u, 0x02, (uint8_t)(_stream_tag << 4));
        uint32_t fmt = hda_verb(0x0a00u, 0x02, 0);
        uint32_t cv = hda_verb(0x0f06u, 0x02, 0);
        uint32_t pc = hda_verb(0x0f07u, 0x03, 0);
        slog("soundd: hdmi codec fmt=%04x conv=%04x pc=%04x\n",
                (unsigned)(fmt & 0xffffu), (unsigned)(cv & 0xffffu),
                (unsigned)(pc & 0xffffu));
        dcn_hdmi_audio_setup();
        return 0;
    }
    /* speaker: DAC 0x03 -> pin 0x17 */
    hda_verb(0x0705u, 0x03, 0);
    hda_verb(0x0705u, 0x17, 0);
    hda_verb(0x0701u, 0x17, 1);
    hda_verb16(0x0200u, 0x03, _fmt);
    hda_verb(0x0706u, 0x03, (uint8_t)(_stream_tag << 4));
    hda_verb(0x03b0u, 0x03, 0);
    hda_verb(0x03b0u, 0x17, 0);
    hda_verb(0x0707u, 0x17, 0x40);
    /* headphone: DAC 0x02 -> pin 0x21 */
    hda_verb(0x0705u, 0x02, 0);
    hda_verb(0x0705u, 0x21, 0);
    hda_verb(0x0701u, 0x21, 0);
    hda_verb16(0x0200u, 0x02, _fmt);
    hda_verb(0x0706u, 0x02, (uint8_t)(_stream_tag << 4));
    hda_verb(0x03b0u, 0x02, 0);
    hda_verb(0x03b0u, 0x21, 0);
    hda_verb(0x0707u, 0x21, 0xc0);
    hda_verb(0x070cu, 0x21, 0x02);
    return 0;
}

static void stream_stop(void) {
    if(!_hw_ok)
        return;
    uint32_t c = rd32(_regs, _sd_base + 0x00u);
    wr32(_regs, _sd_base + 0x00u, c & ~0x02u);
    _running = 0;
}

static int stream_prepare(void) {
    if(hda_hw_init() != 0)
        return -1;
    stream_stop();
    uint32_t sd = _sd_base;
    uint32_t c = rd32(_regs, sd + 0x00u);
    wr32(_regs, sd + 0x00u, c & ~(0x1fu | 0x02u));
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) | 0x01u);
    for(int i = 0; i < 200; i++) {
        if(rd32(_regs, sd + 0x00u) & 0x01u)
            break;
        usleep(100);
    }
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) & ~0x01u);
    for(int i = 0; i < 200; i++) {
        if(!(rd32(_regs, sd + 0x00u) & 0x01u))
            break;
        usleep(100);
    }
    if(!_ring_clean) {
        sound_zero(_ring, RING_SIZE);
        _ring_clean = 1;
    }
    else if(_ring_dirty > 0) {
        sound_zero(_ring, _ring_dirty);
    }
    _ring_dirty = 0;
    c = rd32(_regs, sd + 0x00u);
    c &= ~((0x0fu << 20) | 0x1eu | 0x02u | 0x01u);
    c |= (_stream_tag & 0x0fu) << 20;
    wr32(_regs, sd + 0x00u, c);
    wr32(_regs, sd + 0x08u, RING_SIZE);
    wr16(_regs, sd + 0x12u, _fmt);
    wr16(_regs, sd + 0x0cu, BDL_ENTRIES - 1u);
    wr32(_regs, sd + 0x18u, (uint32_t)_bdl_pa);
    wr32(_regs, sd + 0x1cu, (uint32_t)(_bdl_pa >> 32));
    if(!_codec_ready || _codec_fmt != _fmt) {
        if(configure_codec() != 0)
            return -1;
        _codec_fmt = _fmt;
        _codec_ready = 1;
    }
    _written = 0;
    _consumed = 0;
    _last_lpib = 0;
    __sync_synchronize();
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) | 0x02u);
    _running = 1;
    if(!_hdmi) {
        if(!bsp_cs35l41_ready())
            slog("soundd: cs35l41 init rc=%d\n", bsp_cs35l41_init());
        else
            bsp_cs35l41_set_mute(0);
    }
    slog("soundd: started sd=%x ctl=%08x sts=%02x lpib=%u cbl=%u fmt=%04x bdl=%08x\n",
            (unsigned)sd, (unsigned)rd32(_regs, sd + 0x00u),
            (unsigned)rd8(_regs, sd + 0x03u),
            (unsigned)rd32(_regs, sd + 0x04u),
            (unsigned)rd32(_regs, sd + 0x08u),
            (unsigned)rd16(_regs, sd + 0x12u),
            (unsigned)rd32(_regs, sd + 0x18u));
    return 0;
}

static void capture_stop(void) {
    if(!_hw_ok || _hdmi)
        return;
    if(_cap_running) {
        update_cap_pos();
        uint32_t d = _cap_written >= RING_SIZE ?
                RING_SIZE : (uint32_t)_cap_written + 4096u;
        if(d > RING_SIZE)
            d = RING_SIZE;
        if(d > _cap_dirty)
            _cap_dirty = d;
    }
    uint32_t c = rd32(_regs, _cap_sd_base + 0x00u);
    wr32(_regs, _cap_sd_base + 0x00u, c & ~0x02u);
    hda_verb(0x0706u, 0x08, 0);
    _cap_running = 0;
}

static int capture_prepare(void) {
    if(_hdmi)
        return -1;
    if(hda_hw_init() != 0)
        return -1;
    capture_stop();
    uint32_t sd = _cap_sd_base;
    uint32_t c = rd32(_regs, sd + 0x00u);
    wr32(_regs, sd + 0x00u, c & ~(0x1fu | 0x02u));
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) | 0x01u);
    for(int i = 0; i < 200; i++) {
        if(rd32(_regs, sd + 0x00u) & 0x01u)
            break;
        usleep(100);
    }
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) & ~0x01u);
    for(int i = 0; i < 200; i++) {
        if(!(rd32(_regs, sd + 0x00u) & 0x01u))
            break;
        usleep(100);
    }
    if(!_cap_clean) {
        sound_zero(_cap_ring, RING_SIZE);
        _cap_clean = 1;
    }
    else if(_cap_dirty > 0) {
        sound_zero(_cap_ring, _cap_dirty);
    }
    _cap_dirty = 0;
    _cap_written = 0;
    _cap_read = 0;
    _cap_last_lpib = 0;
    c = rd32(_regs, sd + 0x00u);
    c &= ~((0x0fu << 20) | 0x1eu | 0x02u | 0x01u);
    c |= (_cap_tag & 0x0fu) << 20;
    wr32(_regs, sd + 0x00u, c);
    wr32(_regs, sd + 0x08u, RING_SIZE);
    wr16(_regs, sd + 0x12u, _fmt);
    wr16(_regs, sd + 0x0cu, BDL_ENTRIES - 1u);
    wr32(_regs, sd + 0x18u, (uint32_t)_cap_bdl_pa);
    wr32(_regs, sd + 0x1cu, (uint32_t)(_cap_bdl_pa >> 32));
    if(!_cap_codec_ready || _cap_codec_fmt != _fmt) {
        hda_verb(0x0705u, 0x01, 0);
        hda_verb(0x0705u, 0x08, 0);
        hda_verb(0x0705u, 0x23, 0);
        hda_verb(0x0705u, 0x12, 0);
        hda_verb(0x0707u, 0x12, 0x20);
        for(uint32_t i = 0; i < 4; i++)
            hda_verb((uint16_t)(0x0370u | i), 0x23, 0x80);
        hda_verb(0x0374u, 0x23, 0x00);
        hda_verb(0x0370u, 0x08, 0x17);
        hda_verb16(0x0200u, 0x08, _fmt);
        _cap_codec_fmt = _fmt;
        _cap_codec_ready = 1;
    }
    /* capture_stop releases the stream id; restore it before every start */
    hda_verb(0x0706u, 0x08, (uint8_t)(_cap_tag << 4));
    __sync_synchronize();
    wr32(_regs, sd + 0x00u, rd32(_regs, sd + 0x00u) | 0x02u);
    _cap_running = 1;
    slog("soundd: capture start sd=%x tag=%u fmt=%04x\n",
            (unsigned)_cap_sd_base, (unsigned)_cap_tag, (unsigned)_fmt);
    return 0;
}

static int capture_snapshot(proto_t *out) {
    uint32_t lpib = _hw_ok ?
            (rd32(_regs, _cap_sd_base + 0x04u) & (RING_SIZE - 1u)) : 0;
    uint32_t start = lpib >= CAP_SNAPSHOT_SIZE ?
            lpib - CAP_SNAPSHOT_SIZE : 0;
    uint8_t tmp[CAP_SNAPSHOT_SIZE];
    uint32_t first = CAP_SNAPSHOT_SIZE;
    if(start + first > RING_SIZE)
        first = RING_SIZE - start;
    sound_copy(tmp, _cap_ring + start, first);
    if(first < CAP_SNAPSHOT_SIZE)
        sound_copy(tmp + first, _cap_ring, CAP_SNAPSHOT_SIZE - first);
    PF->init(out)->addi(out, _cap_running);
    PF->addi(out, (int32_t)lpib);
    PF->add(out, tmp, (int32_t)CAP_SNAPSHOT_SIZE);
    return 0;
}

static int sound_write(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        const void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;
    if(size <= 0)
        return 0;
    if(!_running)
        return -1;
    int free = ring_free();
    for(int i = 0; free <= 0 && i < 2000; i++) {
        usleep(1000);
        free = ring_free();
    }
    if(free <= 0)
        return 0;
    int n = size < free ? size : free;
    uint32_t off = (uint32_t)(_written % RING_SIZE);
    uint32_t chunk = (uint32_t)n;
    if(off + chunk > RING_SIZE)
        chunk = RING_SIZE - off;
    sound_copy(_ring + off, buf, chunk);
    if(chunk < (uint32_t)n)
        sound_copy(_ring, (const uint8_t *)buf + chunk, (uint32_t)n - chunk);
    _written += (uint64_t)n;
    if(_written >= RING_SIZE)
        _ring_dirty = RING_SIZE;
    else if((uint32_t)_written > _ring_dirty)
        _ring_dirty = (uint32_t)_written;
    __sync_synchronize();
    return n;
}

static int sound_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;
    if(size <= 0 || !_cap_running)
        return VFS_ERR_RETRY;
    update_cap_pos();
    if(_cap_written - _cap_read > RING_SIZE)
        _cap_read = _cap_written - RING_SIZE;
    uint64_t avail = _cap_written - _cap_read;
    if(avail == 0)
        return VFS_ERR_RETRY;
    int n = size < (int)avail ? size : (int)avail;
    uint32_t off = (uint32_t)(_cap_read & (RING_SIZE - 1u));
    uint32_t chunk = (uint32_t)n;
    if(off + chunk > RING_SIZE)
        chunk = RING_SIZE - off;
    sound_copy(buf, _cap_ring + off, chunk);
    if(chunk < (uint32_t)n)
        sound_copy((uint8_t *)buf + chunk, _cap_ring, (uint32_t)n - chunk);
    _cap_read += (uint64_t)n;
    return n;
}

static int sound_dev_cntl(vdevice_t *dev, int from_pid, int cmd,
        proto_t *in, proto_t *out, void *p) {
    (void)dev; (void)from_pid; (void)p;
    if(cmd == CTRL_PCM_DEV_HW) {
        int32_t sz = 0;
        void *raw = proto_read(in, &sz);
        int ret = -1;
        if(raw != NULL && sz >= (int32_t)sizeof(_cfg)) {
            memcpy(&_cfg, raw, sizeof(_cfg));
            int rb = hda_rate_bits(_cfg.rate);
            if(_hdmi && _cfg.rate != 48000 && _cfg.rate != 44100 &&
                    _cfg.rate != 32000)
                rb = -1;
            if(_cfg.bit_depth == 16 && rb >= 0 &&
                    _cfg.channels == 2 && _cfg.period_size > 0 &&
                    _cfg.period_count > 0) {
                _fmt = (uint16_t)(0x0011u | (uint16_t)rb);
                ret = 0;
            }
        }
        PF->init(out)->addi(out, ret);
        return 0;
    }
    if(cmd == CTRL_PCM_DEV_PREPARE) {
        int ret = stream_prepare();
        PF->init(out)->addi(out, ret);
        _prepared = (ret == 0);
        return 0;
    }
    if(cmd == CTRL_PCM_BUF_AVAIL) {
        int ret;
        if(!_running)
            ret = -32; /* -EPIPE */
        else
            ret = ring_free();
        PF->init(out)->addi(out, ret);
        return 0;
    }
    if(cmd == CTRL_PCM_DEV_STATS) {
        update_pos();
        PF->init(out)->addi(out, _running);
        PF->addi(out, (int32_t)_written);
        PF->addi(out, (int32_t)_consumed);
        PF->addi(out, (int32_t)_last_lpib);
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_START) {
        int ret = capture_prepare();
        PF->init(out)->addi(out, ret);
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_STOP) {
        capture_stop();
        PF->init(out)->addi(out, 0);
        return 0;
    }
    if(cmd == CTRL_PCM_CAP_SNAPSHOT) {
        capture_snapshot(out);
        return 0;
    }
    return -1;
}

static int sound_close(vdevice_t *dev, int fd, int from_pid, ewokos_addr_t node,
        fsinfo_t *info, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)node; (void)info; (void)p;
    if(!_hdmi && bsp_cs35l41_ready())
        bsp_cs35l41_set_mute(1);
    stream_stop();
    if(!_hdmi)
        capture_stop();
    if(_irq_ok) {
        x86_msix_request_t st = _irq_req;
        int sr = syscall3(SYS_PLATFORM_CTL, X86_PLATFORM_MSIX_STATUS,
                (ewokos_addr_t)&st, sizeof(st));
        slog("soundd: %s msi irq count=%u recv=%u st_rc=%d intsts=%08x rirbsts=%02x\n",
                _hdmi ? "hdmi" : "alc", (unsigned)_irq_count,
                (unsigned)st.received, sr, (unsigned)rd32(_regs, HDA_INTSTS),
                (unsigned)rd8(_regs, 0x5d));
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *mnt = argc > 1 ? argv[1] : "/dev/sound0";
    _hdmi = argc > 2 && strcmp(argv[2], "hdmi") == 0;
    /* Resolve the optional CS35L41 firmware paths in the normal startup
       context: the first VFS open from inside a device IPC handler costs
       hundreds of ms even when the file is absent. */
    {
        const char *fws[2] = {
            "/usr/lib/firmware/cirrus/cs35l41-dsp1-spk-prot.wmfw",
            "/usr/lib/firmware/cirrus/cs35l41-dsp1-spk-prot.bin"
        };
        for(int i = 0; i < 2; i++) {
            int fd = open(fws[i], O_RDONLY);
            if(fd >= 0)
                close(fd);
        }
    }
    memset(&_cfg, 0, sizeof(_cfg));
    _fmt = 0x0011u;
    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.desc[0] = 's'; dev.desc[1] = 'o'; dev.desc[2] = 'u';
    dev.desc[3] = 'n'; dev.desc[4] = 'd'; dev.desc[5] = 0;
    dev.write = sound_write;
    dev.read = sound_read;
    dev.dev_cntl = sound_dev_cntl;
    dev.close = sound_close;
    device_run(&dev, mnt, FS_TYPE_CHAR, 0666, false);
    return 0;
}
