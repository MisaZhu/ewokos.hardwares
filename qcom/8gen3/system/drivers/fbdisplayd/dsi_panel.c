/*
 * dsi_panel.c - AMOLED panel power control for the Robo & Kala TW220.
 *
 * The Sharp RM69380 12.6" 2.5K AMOLED panel is driven in DSI video mode by
 * the UEFI GOP timing engine; EwokOS only blits pixels into the scan-out.
 * Blank-screen alone leaves the panel emitting (and the DSI link streaming),
 * so powerd's sleep path also needs the panel itself in DCS sleep-in.
 *
 * This module sends short DCS write packets through the DSI controller's
 * command DMA engine, which transmits during the video BLLP (blanking)
 * intervals - the same path Linux msm_dsi_host_cmd_tx() uses for panel
 * commands while video mode is active.  The timing engine is left running:
 * a sleeping panel ignores the stream, and GOP scan-out resumes untouched
 * on wake.  MDP/CTL power-down is deliberately out of scope.
 *
 * Register offsets: Linux drivers/gpu/drm/msm/dsi/{dsi.xml.h,dsi_host.c,
 * dsi_manager.c}, with the DSI 6G shift applied.  The TW220's host is DSI 6G
 * (offset 0 reads 6G_HW_VERSION = 2.5.1), and upstream documents that "from
 * DSI6G(v3), addition of a 6G_HW_VERSION register at offset 0 makes all other
 * registers 4-byte shifted down" - DSI_6G_REG_SHIFT in dsi_host.c.  An
 * earlier revision of this file used the unshifted offsets, which put every
 * write on the wrong register: the command DMA was never triggered and the
 * completion poll read ERR_INT_MASK0, whose bit 0 is permanently set, so
 * every DCS command "succeeded" without ever reaching the panel.  See
 * dsi_probe_pipe() for the layout gate that now prevents that class of bug.
 *
 * Two controllers are described by the SoC (dsi0 0x0ae94000, dsi1 0x0ae96000,
 * each with its own PHY at +0x400) and both are programmed to the same
 * 1280x1600 video timing.  Their register images are byte-identical, but that
 * is NOT evidence of two independent engines: a single-link write was measured
 * to appear in BOTH windows (nop1 left both at pipe 1's DMA_BASE, then nop0
 * left both at pipe 0's), so the two windows alias, at least across the
 * command registers.  Commands are still sent to both - correct if the engines
 * are independent, harmless if they alias - and the physical result is now
 * VERIFIED on the board: sleep-in sent to both pipes blanks the WHOLE
 * 2560x1600 panel (the firmware scan-out is 2560x1600, so both links do carry
 * pixels), and sleep-out + display-on restores all of it.  One command engine
 * driving both links is therefore sufficient; the aliasing does not cost the
 * second half.
 *
 * Everything is mapped lazily on the first command, so boards that never send
 * one (powerd is TW220-only) pay nothing.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>

#include "dsi_panel.h"

#define DSI_PIPES          2U
#define DSI_PHY0           0x0ae94000ULL
#define DSI_PHY1           0x0ae96000ULL
#define DSI_SIZE           0x400U
/* Free slots: fb=0x50000000, rd=0x60000000. */
#define DSI_VA0            0x58400000ULL
#define DSI_VA1            0x58800000ULL

/* DSI 6G: 6G_HW_VERSION occupies offset 0 and shifts the rest down by 4. */
#define DSI_6G_REG_SHIFT   0x04U
#define DSI_REG_HW_VERSION 0x000U
#define DSI_REG_CTRL       (0x000U + DSI_6G_REG_SHIFT)
#define DSI_REG_STATUS0    (0x004U + DSI_6G_REG_SHIFT)
#define DSI_REG_FIFO_STATUS (0x008U + DSI_6G_REG_SHIFT)
#define DSI_REG_ACTIVE_H   (0x020U + DSI_6G_REG_SHIFT)
#define DSI_REG_ACTIVE_V   (0x024U + DSI_6G_REG_SHIFT)
#define DSI_REG_TOTAL      (0x028U + DSI_6G_REG_SHIFT)
#define DSI_REG_DMA_BASE   (0x044U + DSI_6G_REG_SHIFT)
#define DSI_REG_DMA_LEN    (0x048U + DSI_6G_REG_SHIFT)
#define DSI_REG_LANE_STATUS (0x0a4U + DSI_6G_REG_SHIFT)
#define DSI_REG_TRIG_DMA   (0x08cU + DSI_6G_REG_SHIFT)
#define DSI_REG_CMD_DMA_CTRL (0x038U + DSI_6G_REG_SHIFT)
#define DSI_REG_INTR_CTRL  (0x10cU + DSI_6G_REG_SHIFT)
#define DSI_REG_CLK_CTRL   (0x118U + DSI_6G_REG_SHIFT)

#define DSI_HW_VERSION_MAJOR_SHIFT     28U
#define DSI_HW_VERSION_MAJOR_6G        2U
#define DSI_CTRL_ENABLE                0x00000001U
#define DSI_CTRL_VID_MODE_EN           0x00000002U
#define DSI_STATUS0_VIDEO_MODE_ENGINE_BUSY  0x00000008U
#define DSI_IRQ_CMD_DMA_DONE           0x00000001U
#define DSI_IRQ_VIDEO_DONE             0x00010000U
#define DSI_CLK_CTRL_ALL_CLOCKS        0x0000003fU
#define DSI_LANE_STATUS_ULPS_ACTIVE_NOT 0x00001f00U
/* CMD_DMA_CTRL bits (dsi.xml): bit28 FROM_FRAME_BUFFER, bit26 LOW_POWER.
 * Clearing LOW_POWER switches the command DMA to HS transfer mode. */
#define DSI_CMD_DMA_CTRL_FROM_FRAME_BUFFER 0x10000000U
#define DSI_CMD_DMA_CTRL_LOW_POWER         0x04000000U

/* DCS commands (mipi_display.h). */
#define DCS_NOP            0x00U
#define DCS_DISPLAY_OFF    0x28U
#define DCS_SLEEP_IN       0x10U
#define DCS_SLEEP_OUT      0x11U
#define DCS_DISPLAY_ON     0x29U
#define DCS_WRCTRLD        0x53U   /* write CTRL display */
#define DCS_WRDISBV        0x51U   /* set display brightness */

/* WRCTRLD bits: BCTRL (bit5) enables the WRDISBV brightness block, DD
 * (bit3) enables display dimming.  The upstream RM69380 driver
 * (panel-raydium-rm69380.c) writes 0x28 = BCTRL|DD in its init sequence. */
#define DCS_CTRL_BCTRL     0x20U
#define DCS_CTRL_DD        0x08U
#define DCS_WRCTRLD_VALUE  (DCS_CTRL_BCTRL | DCS_CTRL_DD)

/* RM69380 DBV is 11-bit (0-2047) sent MSB-first as a 2-byte DCS long write:
 * the upstream driver calls mipi_dsi_dcs_set_display_brightness_large() and
 * registers max_brightness = 2047.  The dev.cmd surface takes 0-255 and
 * scales it onto that range. */
#define DCS_BRIGHTNESS_MAX 2047U

#define DSI_TX_BUF_SIZE    64U
/* Linux dsi_wait4video_done() caps at 70 ms; dsi_cmd_dma_tx() at 200 ms. */
#define DSI_VIDEO_DONE_TRIES  700
#define DSI_CMD_DMA_TRIES     2000
/* Liveness gate pacing.  FIFO_STATUS/LANE_STATUS transition only ~120 times
 * per second on this link (measured: 616 and 592 transitions across 20000
 * back-to-back 256-register sweeps, i.e. ~5 s) and those transitions cluster
 * around line/frame boundaries, so a read-count loop is the wrong instrument:
 * 4000 iterations of two reads is ~8 ms and saw zero transitions, while a
 * wall-time-paced 125 ms window saw only 2-4.  Pace by the monotonic clock
 * over 200 ms (~12 frames at 60 Hz) and require just one change, because
 * under the unshifted map these offsets are VID_CFG0 / LANE_CTRL - pure
 * configuration that never moves - so a single observed change in ~1000
 * samples is already conclusive. */
#define DSI_LIVENESS_WINDOW_US   200000
#define DSI_LIVENESS_STEP_US     200
#define DSI_LIVENESS_MAX_SAMPLES 4000
#define DSI_LIVENESS_MIN_FIFO    1U
#define DSI_LIVENESS_MIN_LANE    1U

static const uint64_t _dsi_phy[DSI_PIPES] = { DSI_PHY0, DSI_PHY1 };
static const uint64_t _dsi_va[DSI_PIPES]  = { DSI_VA0, DSI_VA1 };

static volatile uint32_t* _dsi[DSI_PIPES];
static uint8_t* _tx[DSI_PIPES];
static uint64_t _tx_pa[DSI_PIPES];
static bool _pipe_failed[DSI_PIPES];
static bool _panel_sleeping;
static bool _dsi_failed;
static bool _dsi_ready;
static int _brightness = -1;   /* last 0-255 level set via dev.cmd, -1 = unset */
static bool _bctrl_enabled;    /* WRCTRLD BCTRL already sent to the panel */

static int panel_set_brightness(int level);

static inline void dsi_wr(int p, uint32_t reg, uint32_t val) {
    _dsi[p][reg / 4U] = val;
}

static inline uint32_t dsi_rd(int p, uint32_t reg) {
    return _dsi[p][reg / 4U];
}

static inline void dsi_dsb(void) {
    __asm__ volatile("dsb sy" ::: "memory");
}

/* msm dsi_set_tx_power_mode(): mode 0 clears CMD_DMA_CTRL.LOW_POWER (HS
 * transfer), mode 1 sets it (LP).  Read-modify-write so FROM_FRAME_BUFFER
 * and BROADCAST_EN are preserved.  The RM69380 driver sends WRDISBV in HS
 * (it clears MIPI_DSI_MODE_LPM around set_display_brightness_large). */
static void dsi_set_tx_power_mode(int p, int mode) {
    uint32_t data = dsi_rd(p, DSI_REG_CMD_DMA_CTRL);

    if (mode == 0)
        data &= ~DSI_CMD_DMA_CTRL_LOW_POWER;
    else
        data |= DSI_CMD_DMA_CTRL_LOW_POWER;
    dsi_wr(p, DSI_REG_CMD_DMA_CTRL, data);
    dsi_dsb();
}

/* Monotonic microseconds since t0, clamped at 0.  Returns 0 if the clock is
 * unavailable; DSI_LIVENESS_MAX_SAMPLES bounds the loop in that case. */
static uint64_t dsi_elapsed_us(const struct timespec* t0) {
    struct timespec now;
    int64_t d;

    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
        return 0;
    d = (int64_t)(now.tv_sec - t0->tv_sec) * 1000000LL +
        (int64_t)(now.tv_nsec - t0->tv_nsec) / 1000LL;
    return d > 0 ? (uint64_t)d : 0;
}

/* Linux ISR pattern (dsi_host.c): read INTR_CTRL and write the value back, so
 * every latched status bit is acked while the mask bits are preserved. */
static inline void dsi_intr_ack(int p) {
    dsi_wr(p, DSI_REG_INTR_CTRL, dsi_rd(p, DSI_REG_INTR_CTRL));
}

/* Refuse to write to this pipe unless the register map is the one this file
 * was written against.  A wrong offset here is not a wrong pixel, it is a
 * write to an unrelated register - which is exactly how the previous revision
 * silently stopped transmitting - so the check is deliberately paranoid and
 * covers three independent kinds of evidence:
 *
 *   1. static identity: 6G_HW_VERSION major, CTRL enable + video mode, and
 *      all six DSI clocks on;
 *   2. static geometry: the shifted ACTIVE_H/ACTIVE_V/TOTAL must decode to a
 *      plausible video mode;
 *   3. liveness: FIFO_STATUS and LANE_STATUS must both move while sampled,
 *      because they are status registers under the shifted map and pure
 *      configuration (VID_CFG0 / LANE_CTRL) under the unshifted one.
 *
 * The liveness test is the only real discriminator: the shifted and unshifted
 * readings of this snapshot happen to satisfy every static check (an
 * unshifted CTRL/STATUS0/CLK_STATUS also has the right bits in the right
 * places), so geometry alone cannot tell them apart.  It must be paced by
 * wall time - see DSI_LIVENESS_* above.
 *
 * Reads only.  Latches per-pipe failure so a bad pipe never gets written. */
static int dsi_probe_pipe(int p, char* why, size_t why_size) {
    uint32_t hw = dsi_rd(p, DSI_REG_HW_VERSION);
    uint32_t ctrl = dsi_rd(p, DSI_REG_CTRL);
    uint32_t clk = dsi_rd(p, DSI_REG_CLK_CTRL);
    uint32_t act_h = dsi_rd(p, DSI_REG_ACTIVE_H);
    uint32_t act_v = dsi_rd(p, DSI_REG_ACTIVE_V);
    uint32_t tot = dsi_rd(p, DSI_REG_TOTAL);
    uint32_t h_start = act_h & 0xffffU, h_end = act_h >> 16;
    uint32_t v_start = act_v & 0xffffU, v_end = act_v >> 16;
    uint32_t h_total = tot & 0xffffU, v_total = tot >> 16;
    uint32_t fifo = dsi_rd(p, DSI_REG_FIFO_STATUS);
    uint32_t lane = dsi_rd(p, DSI_REG_LANE_STATUS);
    unsigned fifo_changes = 0, lane_changes = 0;
    uint64_t elapsed = 0;
    struct timespec t0;
    int i;

    if (hw == 0xffffffffu) {
        snprintf(why, why_size, "hw version all-ones (window not decoded)");
        return -1;
    }
    if ((hw >> DSI_HW_VERSION_MAJOR_SHIFT) != DSI_HW_VERSION_MAJOR_6G) {
        snprintf(why, why_size, "hw version 0x%08x is not DSI 6G major %u",
                (unsigned)hw, (unsigned)DSI_HW_VERSION_MAJOR_6G);
        return -1;
    }
    if ((ctrl & (DSI_CTRL_ENABLE | DSI_CTRL_VID_MODE_EN)) !=
            (DSI_CTRL_ENABLE | DSI_CTRL_VID_MODE_EN)) {
        snprintf(why, why_size, "ctrl 0x%08x: not enabled in video mode",
                (unsigned)ctrl);
        return -1;
    }
    if ((clk & DSI_CLK_CTRL_ALL_CLOCKS) != DSI_CLK_CTRL_ALL_CLOCKS) {
        snprintf(why, why_size, "clk_ctrl 0x%08x: clocks gated", (unsigned)clk);
        return -1;
    }
    if (h_end <= h_start || v_end <= v_start ||
            h_end - h_start < 640U || h_end - h_start > 4096U ||
            v_end - v_start < 480U || v_end - v_start > 4096U) {
        snprintf(why, why_size, "active %ux%u is not a plausible video mode",
                (unsigned)(h_end - h_start), (unsigned)(v_end - v_start));
        return -1;
    }
    if (h_total <= h_end - h_start || v_total <= v_end - v_start) {
        snprintf(why, why_size, "total %ux%u does not enclose active %ux%u",
                (unsigned)h_total, (unsigned)v_total,
                (unsigned)(h_end - h_start), (unsigned)(v_end - v_start));
        return -1;
    }

    (void)clock_gettime(CLOCK_MONOTONIC, &t0);
    for (i = 0; i < DSI_LIVENESS_MAX_SAMPLES; i++) {
        uint32_t f, l;

        if (dsi_elapsed_us(&t0) >= DSI_LIVENESS_WINDOW_US)
            break;
        f = dsi_rd(p, DSI_REG_FIFO_STATUS);
        l = dsi_rd(p, DSI_REG_LANE_STATUS);
        if (f != fifo) {
            fifo_changes++;
            fifo = f;
        }
        if (l != lane) {
            lane_changes++;
            lane = l;
        }
        usleep(DSI_LIVENESS_STEP_US);
    }
    elapsed = dsi_elapsed_us(&t0);
    if (fifo_changes < DSI_LIVENESS_MIN_FIFO ||
            lane_changes < DSI_LIVENESS_MIN_LANE) {
        snprintf(why, why_size, "status registers static over %lluus "
                "(fifo_changes=%u lane_changes=%u): this is not the shifted "
                "DSI 6G map", (unsigned long long)elapsed, fifo_changes,
                lane_changes);
        return -1;
    }
    snprintf(why, why_size, "ok hw=0x%08x ctrl=0x%08x clk=0x%08x "
            "active=%ux%u total=%ux%u fifo_chg=%u lane_chg=%u in %lluus",
            (unsigned)hw, (unsigned)ctrl, (unsigned)clk,
            (unsigned)(h_end - h_start), (unsigned)(v_end - v_start),
            (unsigned)h_total, (unsigned)v_total, fifo_changes, lane_changes,
            (unsigned long long)elapsed);
    return 0;
}

/* Map both controllers, gate them, and grab a small uncached sys_dma buffer
 * per pipe for the command packets (the pool is non-cacheable, so no
 * maintenance is needed around the DMA engine reading it).  Idempotent;
 * latches failure.  A single bad pipe fails the whole module: sleeping only
 * half of a bonded panel is worse than not sleeping at all. */
static int dsi_init(void) {
    unsigned p;

    if (_dsi_ready)
        return 0;
    if (_dsi_failed)
        return -1;

    for (p = 0; p < DSI_PIPES; p++) {
        char why[160];
        ewokos_addr_t va;

        if (_dsi[p] != NULL)
            continue;
        if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)_dsi_va[p],
                    (ewokos_addr_t)_dsi_phy[p], (ewokos_addr_t)DSI_SIZE)
                    != _dsi_va[p]) {
            slog("qcom8gen3 dsi%u: SYS_MEM_MAP failed pa=0x%llx va=0x%llx\n",
                    p, (unsigned long long)_dsi_phy[p],
                    (unsigned long long)_dsi_va[p]);
            _dsi_failed = true;
            return -1;
        }
        _dsi[p] = (volatile uint32_t*)(uintptr_t)_dsi_va[p];

        if (dsi_probe_pipe((int)p, why, sizeof(why)) != 0) {
            slog("qcom8gen3 dsi%u: refusing to write, %s\n", p, why);
            _pipe_failed[p] = true;
            _dsi_failed = true;
            return -1;
        }
        slog("qcom8gen3 dsi%u: gate passed, %s\n", p, why);

        va = dma_alloc(DSI_TX_BUF_SIZE);
        if (va == 0) {
            slog("qcom8gen3 dsi%u: dma alloc failed\n", p);
            _dsi_failed = true;
            return -1;
        }
        _tx_pa[p] = (uint64_t)dma_phy_addr(va);
        if (_tx_pa[p] == 0 || _tx_pa[p] > 0xffffffffULL) {
            slog("qcom8gen3 dsi%u: dma phy addr out of 32-bit range "
                    "(0x%llx)\n", p, (unsigned long long)_tx_pa[p]);
            dma_free(va);
            _dsi_failed = true;
            return -1;
        }
        _tx[p] = (uint8_t*)(uintptr_t)va;
        slog("qcom8gen3 dsi%u: mapped ctrl va=0x%llx tx pa=0x%llx\n", p,
                (unsigned long long)_dsi_va[p], (unsigned long long)_tx_pa[p]);
    }
    _dsi_ready = true;
    return 0;
}

/* Linux dsi_wait4video_eng_busy(): a command only fits in BLLP, so wait for
 * the video engine to finish the active frame and then skip past the blanking
 * interval.  A timeout is logged and ignored, exactly as upstream does. */
static void dsi_wait4video_eng_busy(int p) {
    int i;

    if (!(dsi_rd(p, DSI_REG_STATUS0) & DSI_STATUS0_VIDEO_MODE_ENGINE_BUSY))
        return;
    dsi_intr_ack(p);   /* drop a stale VIDEO_DONE so the wait is for the next */
    for (i = 0; i < DSI_VIDEO_DONE_TRIES; i++) {
        if (dsi_rd(p, DSI_REG_INTR_CTRL) & DSI_IRQ_VIDEO_DONE)
            break;
        usleep(100);
    }
    dsi_intr_ack(p);
    if (i == DSI_VIDEO_DONE_TRIES)
        slog("qcom8gen3 dsi%d: wait for video done timed out\n", p);
    usleep(3000);     /* upstream: 2-4 ms to skip BLLP */
}

/* Send one DCS write packet via the command DMA engine.  Returns 0 on
 * CMD_DMA_DONE, -1 on timeout or an oversized payload.  Unlike the previous
 * revision this really waits for the transfer to complete, so a failure is
 * reported instead of being masked by a permanently-set status bit.
 *
 * MSM in-memory command format (dsi_cmd_dma_add), header bytes swapped:
 *   nparams == 0: short write no-param  DI=0x05, {cmd, 0x00, DI, 0x80}
 *   nparams == 1: short write 1-param   DI=0x15, {cmd, param, DI, 0x80}
 *   nparams >= 2: DCS long write        DI=0x39, {wc_lo, wc_hi, DI, 0xC0}
 *                 followed by {cmd, params...} padded with 0xff to a 4-byte
 *                 boundary; wc counts cmd + params.  Byte 3 MUST carry BIT(6)
 *                 (long packet) in addition to BIT(7) (last packet): without
 *                 it the DMA engine parses the buffer as short packets and
 *                 the long write never reaches the panel - the exact bug that
 *                 made every WRDISBV after the first a silent no-op. */
static int dsi_dcs_write(int p, uint8_t cmd, const uint8_t* params,
        uint32_t nparams) {
    uint32_t len;
    int i;

    if (nparams >= 2) {
        uint32_t wc = nparams + 1U;
        if (wc + 4U > DSI_TX_BUF_SIZE)
            return -1;
        _tx[p][0] = (uint8_t)(wc & 0xffU);
        _tx[p][1] = (uint8_t)(wc >> 8);
        _tx[p][2] = 0x39;
        _tx[p][3] = 0xC0;   /* BIT(7) last + BIT(6) long packet */
        _tx[p][4] = cmd;
        memcpy(_tx[p] + 5, params, nparams);
        len = (wc + 4U + 3U) & ~3U;   /* header + payload, 4-byte aligned */
        memset(_tx[p] + 4U + wc, 0xff, len - (4U + wc));
    } else {
        _tx[p][0] = cmd;
        _tx[p][1] = (nparams == 1) ? params[0] : 0x00;
        _tx[p][2] = (nparams == 1) ? 0x15 : 0x05;
        _tx[p][3] = 0x80;   /* BIT(7) last, BIT(6) clear = short write */
        len = 4U;
    }
    dsi_dsb();

    dsi_wait4video_eng_busy(p);
    dsi_intr_ack(p);

    /* msm_dsi_host_cmd_xfer_commit(): base, len, trigger, barrier. */
    dsi_wr(p, DSI_REG_DMA_BASE, (uint32_t)_tx_pa[p]);
    dsi_wr(p, DSI_REG_DMA_LEN, len);
    dsi_wr(p, DSI_REG_TRIG_DMA, 1U);
    dsi_dsb();

    for (i = 0; i < DSI_CMD_DMA_TRIES; i++) {
        uint32_t st = dsi_rd(p, DSI_REG_INTR_CTRL);
        if (st & DSI_IRQ_CMD_DMA_DONE) {
            dsi_intr_ack(p);
            return 0;
        }
        usleep(100);
    }
    slog("qcom8gen3 dsi%d: cmd 0x%02x dma timeout (intr=0x%08x)\n", p, cmd,
            dsi_rd(p, DSI_REG_INTR_CTRL));
    return -1;
}

/* A bonded panel needs the same command on both links.  Send to both even if
 * the first fails, so a single failure cannot leave the two halves in
 * different DCS states. */
static int panel_write_both(uint8_t cmd, const uint8_t* params,
        uint32_t nparams) {
    unsigned p;
    int rc = 0;

    for (p = 0; p < DSI_PIPES; p++) {
        if (dsi_dcs_write((int)p, cmd, params, nparams) != 0)
            rc = -1;
    }
    return rc;
}

static int panel_cmd_both(uint8_t cmd) {
    return panel_write_both(cmd, NULL, 0);
}

static int panel_sleep(void) {
    if (_panel_sleeping)
        return 0;
    if (dsi_init() != 0)
        return -1;
    if (panel_cmd_both(DCS_DISPLAY_OFF) != 0)
        return -1;
    usleep(20000);
    if (panel_cmd_both(DCS_SLEEP_IN) != 0)
        return -1;
    usleep(120000);
    _panel_sleeping = true;
    _bctrl_enabled = false;   /* sleep-in can reset the panel's control block */
    slog("qcom8gen3 dsi: panel sleep-in\n");
    return 0;
}

static int panel_wake(void) {
    /* Unconditional on purpose: a warm reset (PSCI SYSTEM_RESET) can leave
     * the panel in the DCS state the previous session set - observed as a
     * black screen after reboot that only a cold boot recovers, while every
     * software state reads "on".  Always force sleep-out + display-on; both
     * are no-ops on an already-awake panel, so this is safe on cold boot
     * and on every repeated wake. */
    if (dsi_init() != 0)
        return -1;
    if (panel_cmd_both(DCS_SLEEP_OUT) != 0)
        return -1;
    usleep(120000);
    if (panel_cmd_both(DCS_DISPLAY_ON) != 0)
        return -1;
    usleep(20000);
    _panel_sleeping = false;
    slog("qcom8gen3 dsi: panel sleep-out\n");
    /* DCS sleep-out can restore panel defaults, so a previously requested
     * brightness must be re-sent or the wake comes back at the firmware
     * default level.  Best-effort: a failure here does not undo the wake. */
    if (_brightness >= 0 && panel_set_brightness(_brightness) != 0)
        slog("qcom8gen3 dsi: brightness re-apply after wake failed\n");
    return 0;
}

/* DCS brightness: WRCTRLD(0x53)=BCTRL|DD enables the WRDISBV(0x51) block,
 * then the 11-bit value goes out MSB-first as a 2-param DCS long write (the
 * upstream RM69380 driver uses set_display_brightness_large).  WRCTRLD only
 * needs sending once per power session; _bctrl_enabled is cleared on
 * sleep-in so the wake path re-enables it along with the level. */
static int panel_set_brightness(int level) {
    uint32_t v;
    uint8_t params[2];
    unsigned p;
    int rc;

    if (level < 0 || level > 255)
        return -1;
    if (dsi_init() != 0)
        return -1;

    if (!_bctrl_enabled) {
        uint8_t ctrl = DCS_WRCTRLD_VALUE;
        if (panel_write_both(DCS_WRCTRLD, &ctrl, 1) != 0)
            return -1;
        _bctrl_enabled = true;
    }

    v = ((uint32_t)level * DCS_BRIGHTNESS_MAX + 127U) / 255U;
    params[0] = (uint8_t)(v >> 8);
    params[1] = (uint8_t)(v & 0xffU);
    /* WRDISBV goes out in HS mode: the upstream RM69380 driver clears
     * MIPI_DSI_MODE_LPM around set_display_brightness_large. */
    for (p = 0; p < DSI_PIPES; p++)
        if (_dsi[p] != NULL)
            dsi_set_tx_power_mode((int)p, 0);
    rc = panel_write_both(DCS_WRDISBV, params, 2);
    for (p = 0; p < DSI_PIPES; p++)
        if (_dsi[p] != NULL)
            dsi_set_tx_power_mode((int)p, 1);
    if (rc != 0)
        return -1;
    _brightness = level;
    slog("qcom8gen3 dsi: brightness %d (0x%03x)\n", level, (unsigned)v);
    return 0;
}

/* Diagnostic: send a DCS NOP (0x00) to both pipes.  NOP is defined by the DCS
 * spec as "no operation", so this exercises the entire command-DMA path -
 * gate, DMA_BASE/DMA_LEN/TRIG_DMA, and the CMD_DMA_DONE completion poll -
 * without changing any panel state at all.  It exists so the first real
 * sleep-in is never the first command ever sent: a broken command path shows
 * up here as a dma-timeout instead of as a panel stuck in sleep.
 *
 * The DMA_BASE/DMA_LEN readback is the strongest available proof of the +4
 * shift: these are write-then-read-back registers, so a write that landed on
 * the wrong offset could not come back with the values just written.
 *
 * The mask selects pipes, so "nop0"/"nop1" can write a single link.  Measured
 * result on the TW220: a single-link write DOES show up in both controllers'
 * DMA_BASE, i.e. the two register windows alias across the command registers.
 * So this tool cannot distinguish two independent engines from one engine
 * mirrored twice, and the second half of a bonded panel may never receive a
 * command.  Keep sending to both, and treat "did both halves sleep" as a
 * physical-verification question that these registers cannot answer. */
static char* panel_nop_mask(unsigned mask) {
    char buf[384];
    unsigned p;
    int n = 0;

    if (dsi_init() != 0)
        return strdup("nop: dsi unavailable\n");
    for (p = 0; p < DSI_PIPES; p++) {
        int rc;

        if (!(mask & (1U << p)))
            continue;
        rc = dsi_dcs_write((int)p, DCS_NOP, NULL, 0);
        n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                "dsi%u: nop %s dma_base=0x%08x(wrote 0x%08x) dma_len=%u"
                "(wrote 4) intr=0x%08x status0=0x%08x\n", p,
                rc == 0 ? "dma-done" : "dma-timeout",
                (unsigned)dsi_rd((int)p, DSI_REG_DMA_BASE),
                (unsigned)_tx_pa[p],
                (unsigned)dsi_rd((int)p, DSI_REG_DMA_LEN),
                (unsigned)dsi_rd((int)p, DSI_REG_INTR_CTRL),
                (unsigned)dsi_rd((int)p, DSI_REG_STATUS0));
        if (n >= (int)sizeof(buf) - 1)
            break;
    }
    return strdup(buf);
}

/* Read-only layout report: runs the gate on both pipes and prints what it
 * saw.  Writes nothing, and deliberately does NOT populate _dsi[] or set
 * _dsi_ready, so running a probe can never let a later sleep/wake skip the
 * gate. */
static char* panel_probe(void) {
    char buf[512];
    unsigned p;
    int n = 0;

    for (p = 0; p < DSI_PIPES; p++) {
        char why[200];
        volatile uint32_t* save = _dsi[p];

        if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)_dsi_va[p],
                    (ewokos_addr_t)_dsi_phy[p], (ewokos_addr_t)DSI_SIZE)
                    != _dsi_va[p]) {
            n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                    "dsi%u: map failed\n", p);
            continue;
        }
        /* Point the accessors at the window for the duration of the probe,
         * then restore, so a failed gate leaves no usable mapping behind. */
        _dsi[p] = (volatile uint32_t*)(uintptr_t)_dsi_va[p];
        if (dsi_probe_pipe((int)p, why, sizeof(why)) != 0)
            n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                    "dsi%u: GATE-FAIL %s\n", p, why);
        else
            n += snprintf(buf + n, sizeof(buf) - (size_t)n,
                    "dsi%u: gate-ok %s\n", p, why);
        _dsi[p] = save;
        if (n >= (int)sizeof(buf) - 1)
            break;
    }
    return strdup(buf);
}

char* dsi_panel_dev_cmd(int from_pid, int argc, char** argv) {
    (void)from_pid;
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;

    if (strcmp(argv[0], "help") == 0)
        return strdup(
            "commands:\n"
            "  sleep             DCS display-off + sleep-in (panel low power)\n"
            "  wake              DCS sleep-out + display-on (re-applies brightness)\n"
            "  brightness [N]    query, or set AMOLED level 0-255\n"
            "  panel             panel/dsi/brightness status line\n"
            "  probe             read-only DSI register-layout gate report\n"
            "  nop / nop0 / nop1 DCS NOP to both / pipe0 / pipe1 (DMA path test)\n"
            "  help              this list\n");
    if (strcmp(argv[0], "sleep") == 0)
        return strdup(panel_sleep() == 0 ? "sleeping\n" : "sleep failed\n");
    if (strcmp(argv[0], "wake") == 0)
        return strdup(panel_wake() == 0 ? "awake\n" : "wake failed\n");
    if (strcmp(argv[0], "probe") == 0)
        return panel_probe();
    if (strcmp(argv[0], "nop") == 0)
        return panel_nop_mask(0x3U);
    if (strcmp(argv[0], "nop0") == 0)
        return panel_nop_mask(0x1U);
    if (strcmp(argv[0], "nop1") == 0)
        return panel_nop_mask(0x2U);
    if (strcmp(argv[0], "brightness") == 0) {
        char buf[96];
        int level;

        if (argc < 2) {
            if (_brightness < 0)
                return strdup("brightness=unset\n");
            snprintf(buf, sizeof(buf), "brightness=%d\n", _brightness);
            return strdup(buf);
        }
        level = atoi(argv[1]);
        if (level < 0 || level > 255)
            return strdup("brightness: level must be 0-255\n");
        if (_panel_sleeping)
            return strdup("brightness: panel sleeping\n");
        if (panel_set_brightness(level) != 0)
            return strdup("brightness failed\n");
        snprintf(buf, sizeof(buf), "brightness=%d\n", level);
        return strdup(buf);
    }
    if (strcmp(argv[0], "panel") == 0) {
        char buf[128];
        char bl[16];
        if (_brightness < 0)
            snprintf(bl, sizeof(bl), "unset");
        else
            snprintf(bl, sizeof(bl), "%d", _brightness);
        snprintf(buf, sizeof(buf), "panel=%s dsi=%s brightness=%s\n",
                _panel_sleeping ? "sleeping" : "on",
                _dsi_failed ? "unavailable" : (_dsi_ready ? "mapped" : "idle"),
                bl);
        return strdup(buf);
    }
    return NULL;
}
