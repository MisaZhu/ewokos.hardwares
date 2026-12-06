/* SPDX-License-Identifier: GPL-2.0-only */
/* GPR transport + bring-up orchestrator for the 8gen3 sound card.
 *
 * The reference gaokun-snd driver owns the whole ADSP stack (PAS load, SMEM,
 * SMP2P, GLINK FIFO).  On ewokos the kernel already owns all of that
 * (bsp/adsp_pas.c, "adsp_apps" channel), so this file only keeps the two
 * user-space phases of gaokun-snd/adsp.c: the SPF state query (phase 5) and
 * the persistent playback session (phase 16).  Boot/stop of the ADSP itself
 * stays with powerd.
 *
 * Transport: AUDIO_SEND takes an owned DMA buffer holding a bare GPR packet
 * (the kernel prepends the rpmsg header), AUDIO_RECV copies one reassembled
 * bare GPR packet out.  Both doors are non-blocking; backpressure is reported
 * as RETRY and retried from the feeder loop, never busy-waited. */
#include "backend.h"
#include "playback.h"
#include "protocol.h"
#include "gk_host.h"
#include <qcom8gen3_adsp_pas.h>
#include <ewoksys/dma.h>
#include <ewoksys/syscall.h>
#include <syscalls.h>
#include <stdio.h>
#include <string.h>

#define BE_TX_BYTES 1024U
#define BE_RX_BYTES 512U
#define BE_DRAIN_MAX 8U
#define BE_SPF_TIMEOUT 5000000000ULL
#define BE_SPF_REPROBE 250000000ULL
#define BE_BOOT_TIMEOUT 60000000000ULL
#define BE_SPF_ROUNDS 12U

enum { BE_WAIT = 0, BE_SPF, BE_PLAYBACK, BE_FAILED };

static struct {
    int state;
    ewokos_addr_t tx_va, tx_pa, rx_va, rx_pa;
    uint32_t spf_token, spf_state;
    int response;
    uint64_t deadline, probe_at;
    unsigned rounds;
} be;

static int be_call(uint32_t op, ewokos_addr_t arg, ewokos_addr_t size)
{
    return (int)syscall3(SYS_PLATFORM_CTL, (ewokos_addr_t)op, arg, size);
}

/* gk_audio_send_fn: 0 = sent, 1 = backpressure (retry later), -1 = error. */
static int be_send(void *context, const uint8_t *data, uint32_t bytes)
{
    (void)context;
    if (!be.tx_va || !data || !bytes || bytes > BE_TX_BYTES) return -1;
    memcpy((void *)(uintptr_t)be.tx_va, data, bytes);
    int rc = be_call(QCOM8GEN3_ADSP_AUDIO_SEND, be.tx_pa, bytes);
    if (rc == 0) return 0;
    if (rc == QCOM8GEN3_ADSP_AUDIO_RETRY) return 1;
    return -1;
}

static void be_receive(const uint8_t *data, uint32_t bytes)
{
    if (be.state == BE_PLAYBACK) {
        gaokun_audio_playback_receive(data, bytes);
        return;
    }
    int rc = gk_audio_spf_response(data, bytes, be.spf_token, &be.spf_state);
    if (!rc) be.response = 1;
    else if (rc < 0) be.response = -1;
}

static void be_drain(void)
{
    for (unsigned i = 0; i < BE_DRAIN_MAX; i++) {
        int len = be_call(QCOM8GEN3_ADSP_AUDIO_RECV, be.rx_pa, BE_RX_BYTES);
        if (len <= 0) break;
        if (len > (int)BE_RX_BYTES) len = (int)BE_RX_BYTES;
        be_receive((const uint8_t *)(uintptr_t)be.rx_va, (uint32_t)len);
    }
}

/* The reference journals every bring-up stage to its host checkpoint store;
 * here the same names go to the kernel log so a failed bring-up is traceable
 * with the exact stage that stopped. */
static int be_checkpoint(const char *stage)
{
    slog("8gen3-snd: %s\n", stage);
    return 0;
}

static void be_fail(const char *why)
{
    be.state = BE_FAILED;
    slog("8gen3-snd: backend offline (%s)\n", why);
}

int audio_backend_init(void)
{
    if (be.state == BE_FAILED) return -1;
    if (be.tx_va && be.rx_va) return 0;
    be.tx_va = dma_alloc(BE_TX_BYTES);
    be.rx_va = dma_alloc(BE_RX_BYTES);
    if (!be.tx_va || !be.rx_va) {
        if (be.tx_va) dma_free(be.tx_va);
        if (be.rx_va) dma_free(be.rx_va);
        be.tx_va = be.rx_va = 0;
        be_fail("no DMA buffer for the GPR transport");
        return -1;
    }
    be.tx_pa = dma_phy_addr(be.tx_va);
    be.rx_pa = dma_phy_addr(be.rx_va);
    if (!be.tx_pa || !be.rx_pa) {
        dma_free(be.tx_va);
        dma_free(be.rx_va);
        be.tx_va = be.rx_va = 0;
        be_fail("GPR transport buffer has no physical address");
        return -1;
    }
    be.state = BE_WAIT;
    be.spf_token = 1;
    be.deadline = gk_now_ns() + BE_BOOT_TIMEOUT;
    slog("8gen3-snd: waiting for the ADSP audio channel\n");
    return 0;
}

unsigned audio_backend_ready(void)
{
    return be.state == BE_PLAYBACK && gaokun_audio_playback_ready();
}
unsigned audio_backend_failed(void)
{
    return be.state == BE_FAILED;
}
unsigned audio_backend_can_write(void)
{
    return be.state == BE_PLAYBACK && gaokun_audio_playback_can_write();
}
uint64_t audio_backend_write(const void *data, uint64_t bytes)
{
    if (be.state != BE_PLAYBACK) return 0;
    return gaokun_audio_playback_write(data, bytes);
}
uint64_t audio_backend_volume(uint64_t percent)
{
    if (be.state != BE_PLAYBACK) return 0;
    return gaokun_audio_playback_volume(percent);
}
uint64_t audio_backend_stop(void)
{
    if (be.state != BE_PLAYBACK) return 0;
    return gaokun_audio_playback_control(1);
}
uint64_t audio_backend_stop_state(uint64_t ticket)
{
    if (be.state != BE_PLAYBACK) return (uint64_t)-1;
    return gaokun_audio_playback_control_state(ticket);
}

/* One SPF round expired: the ADSP may still be coming up (powerd boots it
 * asynchronously), so re-probe a bounded number of times before giving up. */
static void be_spf_retry(uint64_t now)
{
    if (++be.rounds >= BE_SPF_ROUNDS) {
        be_fail("AudioReach SPF never answered");
        return;
    }
    be.response = 0;
    be.probe_at = 0;
    be.spf_state = 0;
    be.spf_token++;
    be.deadline = now + BE_SPF_TIMEOUT;
}

void audio_backend_poll(void)
{
    if (be.state == BE_FAILED || !be.tx_va) return;
    be_drain();
    uint64_t now = gk_now_ns();

    if (be.state == BE_WAIT) {
        /* AUDIO_QUERY only answers once the kernel has booted the ADSP. */
        if (be_call(QCOM8GEN3_ADSP_AUDIO_QUERY, 0, 0) != (int)QCOM8GEN3_ADSP_AUDIO_ABI) {
            if (now >= be.deadline) be_fail("ADSP was never booted");
            return;
        }
        be.state = BE_SPF;
        be.response = 0;
        be.probe_at = 0;
        be.spf_state = 0;
        be.rounds = 0;
        be.deadline = now + BE_SPF_TIMEOUT;
        return;
    }

    if (be.state == BE_SPF) {
        if (be.response < 0) {
            slog("8gen3-snd: AudioReach rejected the SPF query\n");
            be_spf_retry(now);
            return;
        }
        if (be.response > 0) {
            if (!be.spf_state) {
                if (now >= be.deadline) {
                    be_spf_retry(now);
                    return;
                }
                if (now - be.probe_at >= BE_SPF_REPROBE) {
                    be.response = 0;
                    be.probe_at = 0;
                    be.spf_token++;
                }
                return;
            }
            slog("8gen3-snd: AudioReach SPF online state=%u\n", be.spf_state);
            /* LPASS bring-up is opt-in: on SC8280XP it leaves ADSP/LPASS state
             * that survives a warm reboot and wedges the next boot inside the
             * kernel audio door (verified on Radxa Q8B, independent of the
             * soundd version).  Until that is fixed, only touch the LPASS
             * hardware when /etc/snd.lpass exists, so normal boots stay
             * reboot-safe. */
            FILE *fp = fopen("/etc/snd.lpass", "r");
            if (!fp) {
                be_fail("LPASS bring-up disabled, create /etc/snd.lpass to enable");
                return;
            }
            fclose(fp);
            if (gaokun_audio_playback_begin(be_send, NULL, be_checkpoint)) {
                be_fail("cannot start persistent playback");
                return;
            }
            be.state = BE_PLAYBACK;
            return;
        }
        if (!be.probe_at) {
            uint8_t packet[40];
            gk_audio_spf_request(packet, be.spf_token);
            int rc = be_send(NULL, packet, sizeof(packet));
            if (rc < 0) {
                /* Channel not open yet: the kernel opens it lazily on SEND,
                 * so keep trying inside this round instead of failing. */
                if (now >= be.deadline) be_spf_retry(now);
                return;
            }
            if (!rc) be.probe_at = now;
        }
        if (now >= be.deadline) be_spf_retry(now);
        return;
    }

    if (be.state == BE_PLAYBACK) {
        if (gaokun_audio_playback_poll() < 0)
            be_fail("playback session quarantined");
    }
}