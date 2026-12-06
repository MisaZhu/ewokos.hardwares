/* SPDX-License-Identifier: GPL-2.0-only */
/* LPASS/PRM/SoundWire bring-up, ported from gaokun-snd/lpass.c.  The
 * playback (hold) path is always compiled in; the register windows are
 * mapped through SYS_MEM_MAP at the same device VAs the reference uses. */
#include "lpass.h"
#include "protocol.h"
#include "soundwire.h"
#include "swr_stream.h"
#include "wsa.h"
#include "gk_host.h"
#include <ewoksys/syscall.h>
#include <syscalls.h>
#include <string.h>
#include <stdio.h>

#define LP_BASE 0x5320000000ULL
#define LP_VA (LP_BASE + 0x00000)
#define LP_WSA (LP_BASE + 0x01000)
#define LP_SWR (LP_BASE + 0x02000)
#define LP_CGCR (LP_BASE + 0x04000)
#define LP_PINS (LP_BASE + 0x05000)
#define LP_SLEW (LP_BASE + 0x07000)
#define LP_AMP (LP_BASE + 0x08000)
#define LP_REQUEST 0x0100100fU
#define LP_RELEASE 0x01001010U
#define LP_REQUEST_RSP 0x02001002U
#define LP_RELEASE_RSP 0x02001003U
#define LP_CORE_PARAM 0x08001032U
#define LP_CLOCK_PARAM 0x0800102cU
#define GK_AUDIO_LPASS_READ(address) (*(volatile uint32_t *)(address))
#define GK_AUDIO_LPASS_WRITE(address, value) (*(volatile uint32_t *)(address) = (value))

static const struct { uint32_t id; uint8_t core; const char *name; } lp_resources[] = {
    {1, 1, "macro-core"}, {2, 1, "DCODEC-core"},
    {0x30c, 0, "TX-mclk"}, {0x30d, 0, "TX-npl"},
    {0x314, 0, "WSA-mclk"}, {0x315, 0, "WSA-npl"},
};
static struct {
    int phase, result, response;
    unsigned acquired, prepared, waiting, saved_count, hold, fw_managed;
    uint32_t token, dsp_status, found, slave_status;
    uint8_t devices[3];
    uint64_t deadline;
    struct { uint64_t address; uint32_t value, mask; } saved[32];
    gk_audio_send_fn send;
    void *context;
    gk_audio_checkpoint_fn checkpoint;
} lp;
static gk_soundwire_s playback_bus, playback_macro;
static uint32_t lp_macro_read(void *context, uint32_t reg)
{
    (void)context; return GK_AUDIO_LPASS_READ(LP_WSA + reg);
}
static void lp_macro_write(void *context, uint32_t reg, uint32_t value)
{
    (void)context; GK_AUDIO_LPASS_WRITE(LP_WSA + reg, value);
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t lp_read(uint64_t address) { return GK_AUDIO_LPASS_READ(address); }
static void lp_write(uint64_t address, uint32_t value)
{
    GK_AUDIO_LPASS_WRITE(address, value);
    __asm__ volatile("dsb sy" ::: "memory");
}
static int lp_stage(const char *name)
{
    return lp.checkpoint ? lp.checkpoint(name) : -1;
}
static void lp_update(uint64_t address, uint32_t mask, uint32_t value)
{
    uint32_t before = lp_read(address);
    unsigned i;
    for (i = 0; i < lp.saved_count; i++) if (lp.saved[i].address == address) break;
    if (i == lp.saved_count) {
        if (i == sizeof(lp.saved) / sizeof(lp.saved[0])) {
            lp.result = -1;
            return;
        }
        lp.saved[i].address = address; lp.saved[i].value = before;
        lp.saved[i].mask = 0; lp.saved_count++;
    }
    lp.saved[i].mask |= mask;
    lp_write(address, (before & ~mask) | (value & mask));
}
static void lp_restore(void)
{
    if (!lp.saved_count) return;
    (void)lp_stage("SoundWire-restore");
    while (lp.saved_count) {
        unsigned i = --lp.saved_count;
        uint64_t address = lp.saved[i].address;
        uint32_t mask = lp.saved[i].mask;
        lp_write(address, (lp_read(address) & ~mask) | (lp.saved[i].value & mask));
    }
}
static void lp_release(int result)
{
    lp_restore(); lp.result = result; lp.phase = 4;
    lp.waiting = lp.prepared = 0;
}

int gaokun_audio_lpass_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    if (lp.phase || !send || !checkpoint) return -1;
    memset(&lp, 0, sizeof(lp));
    lp.phase = 1; lp.token = 0x100;
    lp.send = send; lp.context = context; lp.checkpoint = checkpoint;
    /* Firmware-managed LPASS (tw220/MAKENA): the OEM ADSP image owns the
     * audio-CSR domain and the AP XPU blocks even blind writes there
     * (captured live: CGCR-blind-set wedged the SoC).  With /etc/snd.fw
     * present, skip every LPASS/SoundWire/WSA register touch and run the
     * PCM path as pure GPR + apps-SMMU DMA; failures then surface as DSP
     * error replies instead of a bus hang. */
    FILE *fp = fopen("/etc/snd.fw", "r");
    if (fp) {
        fclose(fp);
        lp.fw_managed = 1;
        slog("8gen3-snd: firmware-managed LPASS mode; AP register bring-up skipped\n");
    }
    return 0;
}
int gaokun_audio_lpass_open(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    int rc = gaokun_audio_lpass_begin(send, context, checkpoint);
    if (!rc) lp.hold = 1;
    return rc;
}
int gaokun_audio_lpass_enable(unsigned enable)
{
    /* In firmware-managed mode the PA belongs to the ADSP image; touching
     * WSA883x registers over SoundWire would hit the blocked audio-CSR
     * domain, so treat enable/mute as firmware-owned no-ops. */
    if (lp.fw_managed) return 0;
    return gaokun_audio_wsa_enable(enable);
}
unsigned gaokun_audio_lpass_fw_managed(void)
{
    return lp.fw_managed;
}
int gaokun_audio_lpass_close(void)
{
    if (lp.phase != 6) return -1;
    if (lp.fw_managed) {
        lp_release(0);
        return 0;
    }
    if (gaokun_audio_wsa_close() || gk_soundwire_stream_close(lp.checkpoint)) {
        lp.phase = -1; return -1;
    }
    lp_release(0);
    return 0;
}

static uint32_t lp_packet(uint8_t packet[80], unsigned index, int release)
{
    uint32_t payload = lp_resources[index].core ? 20 : (release ? 24 : 36);
    uint32_t bytes = 40 + payload;
    memset(packet, 0, 80);
    gk_audio_put32(packet, (bytes << 8) | (6U << 4));
    gk_audio_put32(packet + 4, 2U | (3U << 8));
    gk_audio_put32(packet + 8, 2); gk_audio_put32(packet + 12, 2);
    gk_audio_put32(packet + 16, lp.token);
    gk_audio_put32(packet + 20, release ? LP_RELEASE : LP_REQUEST);
    gk_audio_put32(packet + 36, payload);
    gk_audio_put32(packet + 40, 2);
    gk_audio_put32(packet + 44, lp_resources[index].core ? LP_CORE_PARAM : LP_CLOCK_PARAM);
    gk_audio_put32(packet + 48, payload - 16);
    if (lp_resources[index].core) gk_audio_put32(packet + 56, lp_resources[index].id);
    else {
        gk_audio_put32(packet + 56, 1);
        gk_audio_put32(packet + 60, lp_resources[index].id);
        if (!release) {
            gk_audio_put32(packet + 64, 19200000);
            gk_audio_put32(packet + 68, 1);
        }
    }
    return bytes;
}

void gaokun_audio_lpass_receive(const uint8_t *packet, uint32_t bytes)
{
    if ((lp.phase != 1 && lp.phase != 4) || !lp.waiting || lp.response || !packet || bytes < 24) return;
    uint32_t header = gk_audio_le32(packet), header_bytes = ((header >> 4) & 15U) * 4;
    if ((header & 15U) || header_bytes < 24 || header_bytes > bytes || (header >> 8) != bytes)
        return;
    if ((gk_audio_le32(packet + 4) & GK_AUDIO_GPR_DOMAIN_MASK) != (3U | (2U << 8)) ||
        gk_audio_le32(packet + 8) != 2 || gk_audio_le32(packet + 12) != 2 ||
        gk_audio_le32(packet + 16) != lp.token || bytes - header_bytes < 8) return;
    uint32_t opcode = gk_audio_le32(packet + 20);
    uint32_t status = gk_audio_le32(packet + header_bytes + 4);
    if (opcode != (lp.phase == 4 ? LP_RELEASE_RSP : LP_REQUEST_RSP)) {
        if (opcode != GK_AUDIO_BASIC_RSP || !status ||
            gk_audio_le32(packet + header_bytes) != (lp.phase == 4 ? LP_RELEASE : LP_REQUEST)) return;
    }
    lp.dsp_status = status; lp.response = status ? -1 : 1;
}

static int lp_map(void)
{
    static const struct { uint64_t va, pa, bytes; } regions[] = {
        {LP_VA, 0x3370000, 0x1000}, {LP_WSA, 0x3240000, 0x1000},
        {LP_SWR, 0x3250000, 0x2000}, {LP_CGCR, 0x32a9000, 0x1000},
        {LP_PINS, 0x33ca000, 0x2000}, {LP_SLEW, 0x355a000, 0x1000},
        {LP_AMP, 0xf1b2000, 0x2000},
    };
    if (lp_stage("LPASS-map")) return -1;
    for (unsigned i = 0; i < sizeof(regions) / sizeof(regions[0]); i++)
        if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)regions[i].va,
                (ewokos_addr_t)regions[i].pa, (ewokos_addr_t)regions[i].bytes)
                != (ewokos_addr_t)regions[i].va) return -1;
    return 0;
}

static int lp_hardware_start(void)
{
    if (lp_map() || lp_stage("LPASS-fsgen")) return -1;
    lp_update(LP_VA, 1, 1); lp_update(LP_VA + 4, 3, 3);
    lp_update(LP_VA + 4, 3, 1); lp_update(LP_VA + 0x80, 2, 2);
    lp_update(LP_VA + 8, 1, 1);
    if (lp_stage("LPASS-WSA-clock")) return -1;
    lp_update(LP_WSA + 0x88, 1, 1);
    lp_update(LP_WSA, 1, 1); lp_update(LP_WSA + 4, 1, 1);
    lp_update(LP_WSA + 8, 3, 1);
    /* The WSA SoundWire master sits in its audiocc CGCR reset
     * (0x32a9000+0xb0 bit1, upstream lpasscc-sc8280xp.c
     * LPASS_AUDIO_SWR_WSA_CGCR) out of firmware.  Reading any SWR register
     * while that reset is asserted hangs the LPASS bus and wedges the whole
     * SoC (captured live on tw220), so pulse the reset release BEFORE any
     * SWR access, like the reference gaokun-snd does at SoundWire-start.
     * Do NOT add read-back diagnostics here: reads of the VA/CGCR windows
     * also hung the bus on tw220 (posted writes survive an unclocked domain,
     * reads do not).  The warm-reboot wedge seen on Q8B is a leftover-state
     * issue handled by the /etc/snd.lpass gate in backend.c. */
    if (lp_stage("SoundWire-reset-release")) return -1;
    /* Blind writes on purpose: on tw220 any READ of the audio-CSR window
     * (0x32a9000) hangs the LPASS bus, and lp_update() reads before writing.
     * Posted writes may still land; the fine-grained markers tell whether
     * the write path itself is alive. */
    if (lp_stage("CGCR-blind-set")) return -1;
    lp_write(LP_CGCR + 0xb0, 2);
    gk_sleep_ns(1000ULL);
    if (lp_stage("CGCR-blind-clear")) return -1;
    lp_write(LP_CGCR + 0xb0, 0);
    if (lp_stage("SoundWire-controller-read")) return -1;
    uint32_t version = lp_read(LP_SWR), params = lp_read(LP_SWR + 0x100);
    slog("8gen3-snd: WSA SoundWire version=%x params=%x status=%x\n",
         version, params, lp_read(LP_SWR + 0x14));
    if (version < 0x01030000 || version >= 0x01070000 ||
        (params & 31U) < 6 || ((params >> 5) & 31U) < 2 ||
        (lp_read(LP_SWR + 4) & 1U)) {
        slog("8gen3-snd: unsupported or active SoundWire controller cfg=%x\n", lp_read(LP_SWR + 4));
        return -1;
    }
    lp_update(LP_WSA + 8, 2, 2); lp_update(LP_WSA + 8, 2, 0);
    if (lp_stage("SoundWire-pinmux")) return -1;
    lp_update(LP_PINS, 0x3ff, 2U << 2);
    lp_update(LP_PINS + 0x1000, 0x3ff, (2U << 2) | 2U);
    lp_update(LP_SLEW, 3U << 16, 1U << 16);
    for (unsigned i = 0; i < 2; i++) {
        lp_update(LP_AMP + 0x1000 * i + 4, 2, 2);
        lp_update(LP_AMP + 0x1000 * i, 0x3ff, (1U << 9) | (7U << 6));
    }
    gk_sleep_ns(5000000ULL);
    if (lp_stage("SoundWire-start")) return -1;
    lp_update(LP_SWR + 0x101c, 0xff, 15);
    lp_update(LP_SWR + 0x500, 1, 1);
    lp_update(LP_SWR + 0x204, 0x1ffff, 0x1ffff);
    lp_update(LP_SWR + 0x210, 0xffffffffU, 0);
    lp_update(LP_SWR + 0x1048, 0x3e0000, 0x3e0000);
    lp_update(LP_SWR + 0x1044, 2, 2);
    lp_update(LP_SWR + 0x314, 0x80000007, version >= 0x01050001 ? 0x80000007 : 7);
    lp_update(LP_SWR + 4, 3, 1); lp_update(LP_SWR + 4, 3, 2);
    lp_update(LP_SWR + 4, 3, 3);
    lp.deadline = gk_now_ns() + 1000000000ULL;
    return lp.result ? -1 : lp_stage("SoundWire-enumerate");
}

static void lp_enumerate(void)
{
    uint32_t status = lp_read(LP_SWR + 0x1090);
    if (status != lp.slave_status) {
        slog("8gen3-snd: SoundWire slaves=%x frame_gen=%x irq=%x\n",
             status, lp_read(LP_SWR + 0x14), lp_read(LP_SWR + 0x200));
        lp.slave_status = status;
    }
    for (unsigned dev = 1; dev <= 11; dev++) {
        uint32_t state = (status >> (dev * 2)) & 3U;
        if (state != 1 && state != 2) continue;
        uint32_t a = lp_read(LP_SWR + 0x530 + 8 * dev);
        uint32_t b = lp_read(LP_SWR + 0x534 + 8 * dev);
        uint64_t id = ((uint64_t)__builtin_bswap32(a) << 16) |
                      ((b & 255U) << 8) | ((b >> 8) & 255U);
        unsigned unique = (id >> 40) & 15U;
        if (((id >> 24) & 0xffffU) != 0x217 || ((id >> 8) & 0xffffU) != 0x202 ||
            (id & 255U) || (unique != 1 && unique != 2)) continue;
        if (!(lp.found & (1U << unique)))
            slog("8gen3-snd: WSA883x %s dev=%u id=%llx\n", unique == 1 ? "left" : "right",
                 dev, (unsigned long long)id);
        lp.found |= 1U << unique;
        lp.devices[unique] = dev;
    }
}

static uint32_t lp_swr_read(void *context, uint32_t offset)
{
    (void)context; return lp_read(LP_SWR + offset);
}
static void lp_swr_write(void *context, uint32_t offset, uint32_t value)
{
    (void)context; lp_write(LP_SWR + offset, value);
}
static int lp_codec_probe(void)
{
    if (lp_stage("WSA883x-registers")) return -1;
    gk_soundwire_s bus = {.read=lp_swr_read, .write=lp_swr_write,
        .write_depth=(lp_read(LP_SWR + 0x100) >> 10) & 31U};
    for (unsigned side = 1; side <= 2; side++) {
        uint8_t revision, variant, pa;
        if (gk_soundwire_read8(&bus, lp.devices[side], 0x3401, &revision) ||
            gk_soundwire_read8(&bus, lp.devices[side], 0x3580, &variant) ||
            gk_soundwire_read8(&bus, lp.devices[side], 0x3410, &pa)) {
            slog("8gen3-snd: WSA8830 register read failed side=%u dev=%u fifo=%x\n",
                 side, lp.devices[side], lp_read(LP_SWR + 0x30c));
            return -1;
        }
        if (pa & 1U) return -1;
    }
    return 0;
}

int gaokun_audio_lpass_poll(void)
{
    if (lp.phase == 6) return 0;
    if (lp.phase == 5) return lp.result;
    if (lp.phase <= 0) return -1;
    if (lp.fw_managed) {
        /* No PRM votes, no register bring-up, no enumeration: the firmware
         * already holds the clocks and the SoundWire/WSA configuration. */
        lp.phase = 6;
        return lp_stage("PCM-LPASS-held-firmware") ? -1 : 0;
    }
    if (lp.phase == 2) {
        if (lp_hardware_start()) lp_release(-1);
        else lp.phase = 3;
        return 1;
    }
    if (lp.phase == 3) {
        lp_enumerate();
        if ((lp_read(LP_SWR + 0x14) & 1U) && lp.found == 6) {
            int result = lp_codec_probe();
            if (lp.hold && !result) {
                playback_bus = (gk_soundwire_s){.read = lp_swr_read, .write = lp_swr_write,
                    .write_depth = (lp_read(LP_SWR + 0x100) >> 10) & 31U};
                playback_macro = (gk_soundwire_s){.read = lp_macro_read, .write = lp_macro_write};
                if (lp_stage("PCM-SoundWire-open") ||
                    gk_soundwire_stream_open(&playback_bus, lp.devices[1], lp.devices[2], lp.checkpoint)) {
                    lp_release(-1); return 1;
                }
                if (lp_stage("PCM-WSA-output-open") ||
                    gaokun_audio_wsa_open(&playback_bus, &playback_macro, lp.devices[1], lp.devices[2])) {
                    if (gaokun_audio_wsa_close() || gk_soundwire_stream_close(lp.checkpoint)) {
                        lp.phase = -1; return -1;
                    }
                    lp_release(-1); return 1;
                }
                lp.phase = 6;
                return lp_stage("PCM-LPASS-held") ? -1 : 0;
            }
            lp_release(result);
        }
        else if (gk_now_ns() >= lp.deadline) {
            slog("8gen3-snd: SoundWire enumeration timeout found=%x\n", lp.found);
            lp_release(-1);
        }
        return 1;
    }
    int release = lp.phase == 4;
    if (lp.waiting) {
        if (!lp.response) {
            if (gk_now_ns() < lp.deadline) return 1;
            slog("8gen3-snd: PRM timeout token=%u held=%u; retaining uncertain votes until reboot\n",
                 lp.token, lp.acquired);
            lp.phase = -1; return -1;
        }
        lp.waiting = lp.prepared = 0; lp.token++;
        if (lp.response < 0) {
            if (release) {
                slog("8gen3-snd: PRM release rejected; retaining %u votes until reboot\n", lp.acquired);
                lp.phase = -1; return -1;
            }
            lp_release(-1); return 1;
        }
        if (release) lp.acquired--; else lp.acquired++;
    }
    if (!release && lp.acquired == sizeof(lp_resources) / sizeof(lp_resources[0])) {
        lp.phase = 2; return 1;
    }
    if (release && !lp.acquired) {
        if (lp_stage(lp.result ? "failed-SoundWire-probe" : "SoundWire-probe-complete")) lp.result = -1;
        lp.phase = 5; return lp.result;
    }
    unsigned index = release ? lp.acquired - 1 : lp.acquired;
    if (!lp.prepared) {
        char name[64];
        snprintf(name, sizeof(name), "%s-%s-%s", "LPASS", lp_resources[index].name,
                 release ? "release" : "request");
        if (lp_stage(name)) {
            if (!release) { lp_release(-1); return 1; }
            slog("8gen3-snd: release checkpoint unavailable; freeing confirmed PRM vote\n");
            lp.result = -1;
        }
        lp.prepared = 1; lp.deadline = gk_now_ns() + 3000000000ULL;
    }
    uint8_t packet[80];
    uint32_t bytes = lp_packet(packet, index, release);
    int rc = lp.send(lp.context, packet, bytes);
    if (rc < 0) { lp.phase = -1; return -1; }
    if (rc > 0) {
        if (gk_now_ns() < lp.deadline) return 1;
        if (!release) { lp_release(-1); return 1; }
        lp.phase = -1; return -1;
    }
    lp.waiting = 1; lp.response = 0;
    return 1;
}