/* SPDX-License-Identifier: GPL-2.0-only */
/* apps-SMMU stage-one context for the ADSP audio stream, ported from
 * gaokun-snd/dma.c.  The reference leases the SMMU through its systemd host
 * and allocates pages with alloc_dma/get_shm; here the register window comes
 * from SYS_MEM_MAP and the four pages (3 page-table pages + the 64 KB PCM
 * buffer) come from dma_alloc, which is physically contiguous, page aligned
 * and non-cacheable - exactly what the SMMU walker and the DSP need. */
#include "dma.h"
#include "gk_host.h"
#include <ewoksys/dma.h>
#include <ewoksys/syscall.h>
#include <syscalls.h>
#include <string.h>
#include <stdio.h>

#define AUDIO_SMMU_VA 0x5340000000ULL
#define AUDIO_SMMU_PA 0x15000000ULL
#define AUDIO_SMMU_BYTES 0x100000U
#define AUDIO_SID GK_AUDIO_DMA_SID
#define AUDIO_SMR_VALID (1U << 31)
#define AUDIO_SMMU_READ(off) (*(volatile uint32_t *)(AUDIO_SMMU_VA + (off)))
#define AUDIO_SMMU_WRITE(off, value) (*(volatile uint32_t *)(AUDIO_SMMU_VA + (off)) = (value))
#define AUDIO_SMMU_READ64(off) (*(volatile uint64_t *)(AUDIO_SMMU_VA + (off)))
#define AUDIO_SMMU_WRITE64(off, value) (*(volatile uint64_t *)(AUDIO_SMMU_VA + (off)) = (value))

static struct {
    unsigned attempted, mapped, ready, touched, published, bank_touched, pa_direct;
    uint32_t cb, smr, cb_base, gr1, bits, old_smr, old_s2cr;
    uint64_t iova;
    struct { uint64_t pa, va; } pages[4];
    struct { uint32_t off, wide; uint64_t old; } saved[16];
    unsigned saved_count;
    gk_audio_checkpoint_fn checkpoint;
} audio_dma;

void *gaokun_audio_dma_buffer(void)
{
    return audio_dma.ready ? (void *)(uintptr_t)audio_dma.pages[3].va : 0;
}

/* Address the DSP is told to read: the SMMU IOVA normally, or the raw
 * physical address in firmware-managed PA-direct mode. */
uint32_t gaokun_audio_dma_addr(void)
{
    return audio_dma.pa_direct ? (uint32_t)audio_dma.iova : GK_AUDIO_DMA_IOVA;
}
uint32_t gaokun_audio_dma_addr_hi(void)
{
    /* Keep the SID nibble: it selects the DSP-side stream, unchanged. */
    return GK_AUDIO_DMA_DSP_ADDR_HI;
}

static int dma_record(const char *operation, unsigned index)
{
    char name[64];
    snprintf(name, sizeof(name), "PCM-DMA-%s-%x", operation, index);
    return audio_dma.checkpoint ? audio_dma.checkpoint(name) : -1;
}

static void dma_barrier(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}
void gaokun_audio_dma_publish(void) { dma_barrier(); }
static uint32_t dma_read(uint32_t off) { return AUDIO_SMMU_READ(off); }
void gaokun_audio_dma_dump_fault(void)
{
    if (audio_dma.pa_direct) return;
    if (!audio_dma.ready && !audio_dma.bank_touched) return;
    uint32_t base = audio_dma.cb_base;
    slog("8gen3-snd: audio SMMU fault CB=%u FSR=%x FAR=%llx SYNR=%x,%x GFSR=%x\n",
         audio_dma.cb, dma_read(base + 0x58),
         (unsigned long long)AUDIO_SMMU_READ64(base + 0x60),
         dma_read(base + 0x68), dma_read(base + 0x6c), dma_read(0x48));
}
static int dma_write(uint32_t off, uint32_t value)
{
    AUDIO_SMMU_WRITE(off, value);
    dma_barrier();
    uint32_t actual = dma_read(off);
    uint32_t mask = off == audio_dma.cb_base + 0x10 ? 0x3801fU : 0xffffffffU;
    if ((actual & mask) == (value & mask)) return 0;
    slog("8gen3-snd: DMA register mismatch offset=%x requested=%x actual=%x\n", off, value, actual);
    return -1;
}
static int dma_write64(uint32_t off, uint64_t value)
{
    AUDIO_SMMU_WRITE64(off, value);
    dma_barrier();
    uint64_t actual = AUDIO_SMMU_READ64(off);
    if (actual == value) return 0;
    slog("8gen3-snd: DMA register64 mismatch offset=%x requested=%llx actual=%llx\n",
         off, (unsigned long long)value, (unsigned long long)actual);
    return -1;
}
static int dma_save_write(uint32_t off, uint64_t value, unsigned wide)
{
    if (audio_dma.saved_count == sizeof(audio_dma.saved) / sizeof(audio_dma.saved[0])) return -1;
    if (dma_record(wide ? "write64" : "write", off)) return -1;
    audio_dma.saved[audio_dma.saved_count].off = off;
    audio_dma.saved[audio_dma.saved_count].wide = wide;
    audio_dma.saved[audio_dma.saved_count++].old = wide ? AUDIO_SMMU_READ64(off) : dma_read(off);
    audio_dma.touched = 1;
    if (off >= audio_dma.cb_base && off < audio_dma.cb_base + 4096) audio_dma.bank_touched = 1;
    return wide ? dma_write64(off, value) : dma_write(off, (uint32_t)value);
}
static int dma_sync(void)
{
    AUDIO_SMMU_WRITE(audio_dma.cb_base + 0x610, audio_dma.cb + 1);
    AUDIO_SMMU_WRITE(audio_dma.cb_base + 0x7f0, 0xffffffffU);
    dma_barrier();
    uint64_t deadline = gk_now_ns() + 20000000ULL;
    for (unsigned n = 0; n < 2000; n++) {
        if (!(dma_read(audio_dma.cb_base + 0x7f4) & 1U)) return 0;
        if (gk_now_ns() >= deadline) break;
        gk_sleep_ns(10000ULL);
    }
    return -1;
}
int gaokun_audio_dma_release(void)
{
    audio_dma.ready = 0;
    if (audio_dma.pa_direct) {
        /* No SMMU register was ever touched; just drop the PCM buffer. */
        audio_dma.touched = audio_dma.published = audio_dma.bank_touched = 0;
        audio_dma.saved_count = 0;
    }
    if (audio_dma.touched) {
        if (audio_dma.published && dma_write(0x800 + 4 * audio_dma.smr, audio_dma.old_smr)) goto retain;
        if (audio_dma.bank_touched) {
            (void)dma_record("disable", audio_dma.cb_base);
            if (dma_write(audio_dma.cb_base, 0)) goto retain;
            (void)dma_record("sync", audio_dma.cb_base);
            if (dma_sync()) goto retain;
        }
        while (audio_dma.saved_count) {
            unsigned i = audio_dma.saved_count - 1;
            if (audio_dma.saved[i].off == audio_dma.gr1 + 4 * audio_dma.cb &&
                (audio_dma.saved[i].old & 0x30000U) != 0x10000U) {
                /* Never re-enable a context bank the firmware left disabled. */
                audio_dma.saved_count--;
                continue;
            }
            (void)dma_record("restore", audio_dma.saved[i].off);
            int rc = audio_dma.saved[i].wide ? dma_write64(audio_dma.saved[i].off, audio_dma.saved[i].old) :
                                              dma_write(audio_dma.saved[i].off, (uint32_t)audio_dma.saved[i].old);
            if (rc) goto retain;
            audio_dma.saved_count--;
        }
        if (audio_dma.published && dma_write(0xc00 + 4 * audio_dma.smr, audio_dma.old_s2cr)) goto retain;
        audio_dma.touched = audio_dma.published = audio_dma.bank_touched = 0;
    }
    for (unsigned i = 0; i < 4; i++) {
        if (audio_dma.pages[i].va) {
            (void)dma_record("free", i);
            dma_free((ewokos_addr_t)audio_dma.pages[i].va);
        }
        memset(&audio_dma.pages[i], 0, sizeof(audio_dma.pages[i]));
    }
    return 0;
retain:
    slog("8gen3-snd: DMA teardown unconfirmed; retaining allocations until reboot\n");
    return -1;
}

static int dma_verify(void)
{
    if (dma_record("verify", audio_dma.cb)) return -1;
    dma_barrier();
    const volatile uint64_t *root = (const volatile uint64_t *)(uintptr_t)audio_dma.pages[0].va;
    const volatile uint64_t *middle = (const volatile uint64_t *)(uintptr_t)audio_dma.pages[1].va;
    const volatile uint64_t *leaf = (const volatile uint64_t *)(uintptr_t)audio_dma.pages[2].va;
    for (unsigned i = 0; i < 512; i++) {
        uint64_t r = i == (GK_AUDIO_DMA_IOVA >> 30) ? audio_dma.pages[1].pa | 3U : 0;
        uint64_t m = i == ((GK_AUDIO_DMA_IOVA >> 21) & 511U) ? audio_dma.pages[2].pa | 3U : 0;
        uint64_t l = i < GK_AUDIO_DMA_BYTES / 4096 ?
            (audio_dma.pages[3].pa + 4096U * i) | 0xe43ULL | (3ULL << 53) : 0;
        if (root[i] != r || middle[i] != m || leaf[i] != l) {
            slog("8gen3-snd: DMA table verification failed index=%u\n", i);
            return -1;
        }
    }
    uint64_t ttbr = audio_dma.pages[0].pa | ((uint64_t)(audio_dma.cb + 1) << 48);
    if (AUDIO_SMMU_READ64(audio_dma.cb_base + 0x20) != ttbr ||
        !(dma_read(audio_dma.cb_base) & 1U) ||
        dma_read(0x800 + 4 * audio_dma.smr) != (AUDIO_SMR_VALID | AUDIO_SID) ||
        dma_read(0xc00 + 4 * audio_dma.smr) != audio_dma.cb) {
        slog("8gen3-snd: DMA route verification failed\n");
        return -1;
    }
    return 0;
}

int gaokun_audio_dma_acquire(gk_audio_checkpoint_fn checkpoint)
{
    static const uint8_t bits[] = {32, 36, 40, 42, 44, 48};
    if (audio_dma.ready) return 0;
    if (audio_dma.attempted) return -1;
    if (!checkpoint) return -1;
    audio_dma.checkpoint = checkpoint;
    audio_dma.attempted = 1;
    if (dma_record("map-registers", 0)) goto fail;
    /* Firmware-managed PA-direct: tw220's boot firmware blocks AP access to
     * the apps-SMMU, but the ADSP DMA master (SID 0xc00/0xc01) rides the same
     * SMMU, so XBL must have left its stream usable without AP programming.
     * Skip every SMMU register touch and hand the DSP the raw physical
     * address of the PCM buffer instead of a stage-one IOVA. */
    FILE *fw = fopen("/etc/snd.fw", "r");
    if (fw) {
        fclose(fw);
        audio_dma.pa_direct = 1;
        if (dma_record("allocate", 3)) goto fail;
        ewokos_addr_t va = dma_alloc(GK_AUDIO_DMA_BYTES);
        if (!va) goto fail;
        audio_dma.pages[3].va = va;
        audio_dma.pages[3].pa = dma_phy_addr(va);
        uint64_t pa = audio_dma.pages[3].pa;
        if (!pa || (pa & 4095U) || pa > 0xffffffffULL) goto fail;
        memset((void *)(uintptr_t)va, 0, GK_AUDIO_DMA_BYTES);
        dma_barrier();
        audio_dma.iova = pa;
        audio_dma.ready = 1;
        slog("8gen3-snd: audio DMA PA-direct buffer PA=%llx bytes=%u; AP SMMU programming skipped\n",
             (unsigned long long)pa, GK_AUDIO_DMA_BYTES);
        return 0;
    }
    if (!audio_dma.mapped) {
        if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)AUDIO_SMMU_VA,
                (ewokos_addr_t)AUDIO_SMMU_PA, (ewokos_addr_t)AUDIO_SMMU_BYTES)
                != (ewokos_addr_t)AUDIO_SMMU_VA) goto fail;
        audio_dma.mapped = 1;
    }
    uint32_t id0 = dma_read(0x20), id1 = dma_read(0x24), id2 = dma_read(0x28), scr0 = dma_read(0);
    slog("8gen3-snd: audio SMMU ID=%x,%x,%x control=%x SID=%x\n", id0, id1, id2, scr0, AUDIO_SID);
    unsigned shift = id1 >> 31 ? 16 : 12, pages = 1U << (((id1 >> 28) & 7U) + 1);
    unsigned banks = id1 & 255U, routes = id0 & 255U, first_bank = (id1 >> 16) & 255U;
    if (!(id0 & (1U << 30)) || !(id0 & (1U << 27)) || !banks || !routes ||
        !(id2 & (1U << 12)) || (id2 & 15U) > 5 || ((id2 >> 4) & 15U) > 5 ||
        ((id2 >> 8) & 15U) > 5 || (scr0 & 9U) ||
        ((uint64_t)(pages + banks) << shift) > AUDIO_SMMU_BYTES) {
        slog("8gen3-snd: DMA unsupported SMMU geometry shift=%u pages=%u banks=%u routes=%u\n",
             shift, pages, banks, routes);
        goto fail;
    }
    audio_dma.bits = bits[(id2 & 15U) < ((id2 >> 4) & 15U) ? id2 & 15U : (id2 >> 4) & 15U];
    uint8_t reserved[256] = {0};
    audio_dma.smr = routes;
    for (unsigned i = 0; i < routes; i++) {
        uint32_t smr = dma_read(0x800 + 4 * i), s2cr = dma_read(0xc00 + 4 * i);
        if (smr & AUDIO_SMR_VALID) {
            if (((s2cr >> 16) & 3U) == 0) reserved[s2cr & 255U] = 1;
            if (!((smr ^ AUDIO_SID) & ~((smr >> 16) & 0x7fffU) & 0x7fffU)) {
                slog("8gen3-snd: audio SID overlaps firmware SMR=%u value=%x route=%x\n", i, smr, s2cr);
                goto fail;
            }
        } else if (audio_dma.smr == routes) audio_dma.smr = i;
    }
    if (audio_dma.smr == routes) {
        slog("8gen3-snd: DMA no unused SMR among %u routes\n", routes);
        goto fail;
    }
    for (audio_dma.cb = first_bank; audio_dma.cb < banks; audio_dma.cb++)
        if (!reserved[audio_dma.cb] && !(dma_read((pages + audio_dma.cb) << shift) & 1U)) break;
    if (audio_dma.cb == banks) {
        slog("8gen3-snd: DMA no unused stage-one CB among %u banks\n", banks);
        goto fail;
    }
    audio_dma.gr1 = 1U << shift;
    audio_dma.cb_base = (pages + audio_dma.cb) << shift;
    audio_dma.old_smr = dma_read(0x800 + 4 * audio_dma.smr);
    audio_dma.old_s2cr = dma_read(0xc00 + 4 * audio_dma.smr);
    slog("8gen3-snd: DMA selected CB=%u base=%x SMR=%u old=%x/%x\n",
         audio_dma.cb, audio_dma.cb_base, audio_dma.smr, audio_dma.old_smr, audio_dma.old_s2cr);
    for (unsigned i = 0; i < 4; i++) {
        if (dma_record("allocate", i)) goto fail;
        unsigned size = i == 3 ? GK_AUDIO_DMA_BYTES : 4096;
        ewokos_addr_t va = dma_alloc(size);
        if (!va) goto fail;
        audio_dma.pages[i].va = va;
        audio_dma.pages[i].pa = dma_phy_addr(va);
        if ((audio_dma.pages[i].va & 7U) ||
            !audio_dma.pages[i].pa || (audio_dma.pages[i].pa & 4095U) ||
            audio_dma.pages[i].pa >= (1ULL << audio_dma.bits) ||
            size > (1ULL << audio_dma.bits) - audio_dma.pages[i].pa) goto fail;
        memset((void *)(uintptr_t)audio_dma.pages[i].va, 0, size);
    }
    uint64_t *root = (uint64_t *)(uintptr_t)audio_dma.pages[0].va;
    uint64_t *middle = (uint64_t *)(uintptr_t)audio_dma.pages[1].va;
    uint64_t *leaf = (uint64_t *)(uintptr_t)audio_dma.pages[2].va;
    root[GK_AUDIO_DMA_IOVA >> 30] = audio_dma.pages[1].pa | 3U;
    middle[(GK_AUDIO_DMA_IOVA >> 21) & 511U] = audio_dma.pages[2].pa | 3U;
    for (unsigned i = 0; i < GK_AUDIO_DMA_BYTES / 4096; i++)
        leaf[i] = (audio_dma.pages[3].pa + 4096U * i) | 0xe43ULL | (3ULL << 53);
    dma_barrier();
    uint64_t ttbr = audio_dma.pages[0].pa | ((uint64_t)(audio_dma.cb + 1) << 48);
    uint32_t base = audio_dma.cb_base;
    if (dma_save_write(audio_dma.gr1 + 4 * audio_dma.cb, 0x1f300, 0) ||
        dma_save_write(audio_dma.gr1 + 0x800 + 4 * audio_dma.cb, 1, 0) ||
        dma_save_write(base + 0x10, (7U << 15) | (1U << 4) | (id2 & 15U), 0) ||
        dma_save_write(base + 0x30, (1U << 23) | (2U << 12) | 32U, 0) ||
        dma_save_write(base + 0x20, ttbr, 1) ||
        dma_save_write(base + 0x28, (uint64_t)(audio_dma.cb + 1) << 48, 1) ||
        dma_save_write(base + 0x38, 0x44, 0) || dma_save_write(base + 0x3c, 0, 0) ||
        dma_record("init-sync", base) || dma_sync() || dma_save_write(base, 0x27, 0)) goto fail;
    audio_dma.published = 1;
    if (dma_write(0xc00 + 4 * audio_dma.smr, audio_dma.cb) ||
        dma_write(0x800 + 4 * audio_dma.smr, AUDIO_SMR_VALID | AUDIO_SID)) goto fail;
    if (dma_verify()) goto fail;
    slog("8gen3-snd: audio DMA mapped SID=%x CB=%u SMR=%u IOVA=%x PA=%llx bytes=%u\n",
         AUDIO_SID, audio_dma.cb, audio_dma.smr, GK_AUDIO_DMA_IOVA,
         (unsigned long long)audio_dma.pages[3].pa, GK_AUDIO_DMA_BYTES);
    audio_dma.ready = 1;
    return 0;
fail:
    slog("8gen3-snd: audio DMA setup failed; PCM offline\n");
    (void)gaokun_audio_dma_release();
    return -1;
}