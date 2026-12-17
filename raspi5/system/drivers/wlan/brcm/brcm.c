#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <tinyjson/tinyjson.h>
#include <ewoksys/klog.h>
#include <pthread.h>
#include <string.h>
#include <sys/time.h>

#include <types.h>
#include <utils/skb.h>
#include <utils/utils.h>
#include <utils/qbuf.h>
#include <utils/log.h>
#include <utils/config.h>
#include <utils/pbkdf2.h>
#include <sdio/sdio.h>
#include <sdio/mmc.h>
#include <sdio/sdhci.h>

#include <ewoksys/ipc.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/vfsc.h>
#include <ewoksys/kernel_tic.h>

#include "../platform.h"

#include "brcm.h"
#include "chip.h"
#include "firmware.h"
#include "chipcommon.h"
#include "command.h"
#include "soc.h"
#include "brcm_hw_ids.h"
#include "bcma.h"
#include "bcma_driver_chipcommon.h"

#define BRCMF_BSS_INFO_VERSION 109
#define WL_ESCAN_RESULTS_FIXED_SIZE \
    (sizeof(struct brcmf_escan_result_le) - sizeof(struct brcmf_bss_info_le))


#define ALIGNMENT   4
#define MAX_FRAME_SIZE  2048
/* headroom for the 16-byte SDPCM header pushed by brcmf_sdio_txpkt_prep */
#define SDPCM_TX_HEADROOM 16

#define TXQLEN      2048    /* bulk tx queue length */
#define TXHI        (TXQLEN - 256)  /* turn on flow control above TXHI */
#define TXLOW       (TXHI - 256)    /* turn off flow control below TXLOW */
#define PRIOMASK    7
#define TXRETRIES   2   /* # of retries for tx frames */
#define BRCMF_RXBOUND   128  /* Default for max rx frames in
                 one scheduling */
#define BRCMF_TXBOUND   20  /* Default for max tx frames in
                 one scheduling */
#define BRCMF_TXMINMAX  1   /* Max tx frames if rx still pending */
#define MEMBLOCK    2048    /* Block size used for downloading
                 of dongle image */
#define MAX_DATA_BUF    (32 * 1024) /* Must be large enough to hold
                 biggest possible glom */
#define BRCMF_RAMRW_CHUNK   4096
#define BRCMF_RAMRW_SCRATCH (BRCMF_RAMRW_CHUNK + 4)
#define BRCMF_FIRSTREAD (1 << 6)
#define BRCMF_CONSOLE   10  /* watchdog interval to poll console */
/*
 * usleep() is tick-quantised: sleep_counter is only decremented from
 * the kernel timer IRQ, so N us costs ceil(N / tick) ticks. At the shipped
 * timer_freq of 1024Hz (tick = 976us) a 1000us request left 24us on the
 * counter and always slept TWO ticks (~1.95ms), which doubled the gap
 * between DPC polls of the SDIO interrupt flag. 400us is below the tick
 * period for every timer_freq the kernel accepts (>= 256Hz), so the busy
 * cadence now lands on the first tick (0..976us, ~490us average).
 */
#define BRCMF_WORKER_BUSY_SLEEP_US 400U
/*
 * CONNECTED idle cap raised 2ms -> 10ms: the worker polls the SDIO
 * interrupt flag once per sleep cycle, so a 2ms cap woke it 500x/s
 * even with zero traffic, which was a major contributor to wland's
 * idle CPU burn on raspix. 10ms (100Hz) keeps first-packet latency
 * acceptable while cutting the idle poll rate ~5x. RX frames arriving
 * during a sleep window are still picked up on the next cycle via
 * brcmf_worker_irq_pending(), so nothing is lost.
 */
#define BRCMF_WORKER_CONNECTED_IDLE_MAX_US 10000U
#define BRCMF_WORKER_DISCONNECTED_IDLE_MAX_US 20000U
#define BRCMF_WORKER_IDLE_STEP_US 1000U
/*
 * Cap on a single sdhci_card_irq_wait() park. The delivery token wake is
 * what bounds first-packet latency, but the housekeeping in the worker
 * loop (rxskip/rxpending watchdogs, next_console, next_housekeeping_ms,
 * brcmf_run_pending_cmd polling) has no event source and still needs to
 * tick. 10ms keeps that cadence at ~100Hz worst case, matching today's
 * CONNECTED idle cap so nothing regresses if the IRQ path is disabled.
 */
#define SDHCI_CARD_IRQ_WAIT_SLICE_US 10000U
/*
 * Backstop for the sleep_us=0 fast loop: after this many consecutive
 * zero-sleep iterations, force a short yield. Real bursts keep making
 * progress (each iteration does SDIO work), but if a pending-io
 * condition ever wedges true (e.g. TX queue stuck non-empty behind a
 * failing SDIO path) the worker would otherwise pin the CPU at 100%.
 * Cost to genuine throughput: one 200us yield per 64 working loops.
 */
#define BRCMF_WORKER_SPIN_FALLBACK_LOOPS 64U
#define BRCMF_WORKER_SPIN_FALLBACK_SLEEP_US 200U
/* pending-io claims work but nothing is moving: the predicate is stuck
 * (wedged rxpending, phantom credits), not a burst. Poll at this bounded
 * cadence while the wall-clock recoveries (rxskip 200ms, rxpending 2s,
 * rxfail thresholds) run, instead of burning the CPU at sleep_us=0. */
#define BRCMF_WORKER_STALL_SLEEP_US 1000U
#define BRCMF_DPC_SLOW_USEC 5000U
#define BRCMF_WORKER_POST_SLOW_DPC_YIELD_US 500U
/*
 * SDIO control-plane spacing, not the radio, is what caps this bus.
 *
 * Every func0 or func1 access pays SDHCI_MIN_CMD_GAP_US (250us) of
 * issue-side gap before the command can even be committed; a func2 data
 * transfer pays only SDHCI_MIN_CMD_GAP_F2_US (25us). The worker used to pay
 * the expensive class twice per iteration -- a func0 CMD52 read of
 * SDIO_CCCR_INTx to ask "did the card ring?", then a func1 intstatus read
 * plus intstatus write at the top of brcmf_sdio_dpc() -- so roughly 750us per
 * worker iteration was spent asking whether there was work instead of moving
 * it, and the func2 payload transfers were the cheap part.
 *
 * Both questions get a cheaper answer:
 *  - "did the card ring?" is sdhci_card_irq_pending(), a plain MMIO read of
 *    the DAT1 assertion the host controller already latched;
 *  - the func1 intstatus pair is issued only when something actually rang,
 *    when readframes still expects more data, or when the bounded poll
 *    interval below has elapsed.
 *
 * The interval is what makes skipping safe. If the card turns out not to
 * drive DAT1 at all, the func0 probe still runs exactly as often as before
 * (it is only short-circuited when the latch already said yes) and the
 * intstatus pair is still forced every BRCMF_DPC_INTR_POLL_MAX_MS, so a
 * missed I_HMB_FC_CHANGE or I_HMB_FRAME_IND delays the bus by a bounded few
 * milliseconds instead of wedging it.
 */
#define BRCMF_DPC_INTR_POLL_MAX_MS 2U
#define BRCMF_CTL_FAST_POLL_LOOPS 8U
#define BRCMF_CTL_MEDIUM_POLL_LOOPS 32U
#define BRCMF_CTL_FAST_SLEEP_US 250U
#define BRCMF_CTL_MEDIUM_SLEEP_US 1000U
#define BRCMF_CTL_SLOW_SLEEP_US 4000U
#define BRCMF_CTL_TX_TIMEOUT_US 50000U
#define BRCMF_CTL_RX_TIMEOUT_US 1000000U
/*
 * Drain a larger TX batch per worker wakeup so bulk transfers spend less
 * time bouncing between the scheduler and the SDIO path. The queue itself
 * is still bounded to 128 frames, so 64 keeps latency reasonable while
 * halving the number of wakeups needed for large writes.
 */
#define BRCMF_TX_BATCH_LIMIT 64
/*
 * Download throughput on Pi5 is ACK-limited once the SDIO bus is stable:
 * the board sends steadily, but the inbound TCP ACK stream can arrive in
 * short bursts and overflow the old 128-slot software RX queue. Those
 * dropped ACKs collapse the sender's effective window even though the SDIO
 * path is healthy, so transient bursts must be absorbed instead of dropped.
 */
#define BRCMF_RX_QUEUE_SLOTS 1024
#define BRCMF_TX_QUEUE_SLOTS 128
#define BRCMF_TX_QUEUE_HIGH_WATERMARK \
    (BRCMF_TX_QUEUE_SLOTS - (BRCMF_TX_BATCH_LIMIT / 2))
#define BRCMF_TX_QUEUE_LOW_WATERMARK \
    (BRCMF_TX_QUEUE_SLOTS - BRCMF_TX_BATCH_LIMIT)
/*
 * Leave enough software-RX queue headroom for one in-flight SDIO
 * readframes burst. The actual reserve is derived from bus->rxbound at
 * runtime so the pause threshold follows the active read budget instead
 * of relying on a nearly-full fixed watermark.
 */
#define BRCMF_RX_QUEUE_INFLIGHT_RESERVE_MIN 1
#define BRCMF_RX_QUEUE_LOW_WATERMARK (BRCMF_RX_QUEUE_SLOTS / 2)
#define BRCMF_QUEUE_DROP_LOG_STEP 64U
#define BRCMF_RX_FAIL_RECOVER_THRESHOLD 8U
#define BRCMF_TX_FAIL_RECOVER_THRESHOLD 6U
#define BRCMF_SCAN_RETRY_TICK 5000U
#define BRCMF_RX_DROP_PRESSURE_DEPTH (BRCMF_RX_QUEUE_SLOTS / 2)
#define BRCMF_RX_DROP_STALL_MS 500U
/*
 * Broadcast storm protection: broadcast frames (ARP/IP) are never
 * dropped by the normal CONNECTED filter, so without a rate limit a
 * broadcast storm fills the whole 128-slot RX queue and starves the
 * unicast traffic that actually matters (TCP data/ACKs, ARP replies
 * to us). Normal background broadcast chatter is well below 10 pps;
 * allow bursts up to BRCMF_BC_LIMIT_MAX_PKTS per window and drop the
 * rest before they can occupy queue slots.
 */
#define BRCMF_BC_LIMIT_WINDOW_MS 100U
#define BRCMF_BC_LIMIT_MAX_PKTS 8U
/*
 * ARP-specific ceiling: ARP who-has broadcasts used to be fully exempt
 * from the broadcast limiter, so an ARP flood on the LAN still filled
 * all 128 RX queue slots — and every request targeting our IP made the
 * stack fire an unconditional reply, amplifying the flood onto the TX
 * path. Legitimate ARP resolution chatter is a few pps even on busy
 * networks, so a ceiling well above the generic broadcast one keeps
 * resolution working while still bounding the flood.
 */
#define BRCMF_ARP_LIMIT_MAX_PKTS 24U
#define BRCMF_RX_READER_KICK_STALL_MS 200U
#define BRCMF_RX_READER_KICK_INTERVAL_MS 100U
#define BRCMF_SCAN_CACHE_MAX 64
/*
 * Async dev-cmd slot: "scan"/"connect" from net_dev_cmd are queued here
 * and executed by the worker thread (BRCMF_CMD_*). Firmware dcmd round
 * trips busy-poll the SDIO bus up to a second per command; running them
 * in the vdevice IPC handler froze every other client behind the
 * kernel's single IPC task slot and raced the worker's own DPC for the
 * bus, pinning the CPU and corrupting connect sequences.
 */
#define BRCMF_CMD_NONE 0U
#define BRCMF_CMD_SCAN 1U
#define BRCMF_CMD_CONNECT 2U
#define BRCMF_MANUAL_CONNECT_GUARD_MS 15000U
#define BRCMF_SCAN_TIMEOUT_MS 15000U
#define BRCMF_CONNECT_TIMEOUT_MS 15000U
#define BRCMF_RXPENDING_STUCK_MS 2000U   /* rxpending without frame reads timeout */
#define BRCMF_FW_LIVENESS_MS 30000U      /* firmware liveness watchdog (CONNECTED) */
/*
 * Full-chip recovery: the BCM43455 firmware intermittently fails to come
 * up (no DEVREADY after download, dead command path). Instead of dying
 * permanently the driver power-cycles WL_REG_ON, re-enumerates the SDIO
 * card and re-downloads the firmware.
 */
#define BRCMF_MAX_INIT_ATTEMPTS 3
#define BRCMF_MAX_RESTART_ROUNDS 10
/* a link that stays CONNECTED this long counts as recovered: the lifecycle
   restart counter is reset so transient recovery storms spread across
   uptime never accumulate into a permanent give-up */
#define BRCMF_STABLE_RESET_MS 300000U
#define BRCMF_FW_DEAD_SCAN_STREAK 3
/*
 * Repeated link resets with no successful join in between mean the
 * firmware is wedged in a failing recovery loop (mpc/escan dcmds keep
 * erroring, deauth/link events repeat every scan cycle). The dead-scan
 * streak only catches consecutive scan command failures; this watchdog
 * catches the intermittent-failure variant and forces the same full
 * chip restart instead of spinning forever.
 */
#define BRCMF_RECOVERY_RESTART_STREAK 8
#define BRCMF_INIT_PROBE_TIMEOUT_MS 60000U
#define BRCMF_INIT_PREINIT_TIMEOUT_MS 30000U
#define ETH_P_IP 0x0800U
#define ETH_P_ARP 0x0806U
#define ETH_P_IPV6 0x86DDU
#define BRCMF_E_SET_SSID 0U
#define BRCMF_E_AUTH 3U
#define BRCMF_E_DEAUTH 5U
#define BRCMF_E_DEAUTH_IND 6U
#define BRCMF_E_ASSOC 7U
#define BRCMF_E_DISASSOC 11U
#define BRCMF_E_DISASSOC_IND 12U
#define BRCMF_E_LINK 16U
#define BRCMF_E_ROAM 19U
#define BRCMF_E_TXFAIL 20U
#define BRCMF_E_SCAN_COMPLETE 26U
#define BRCMF_E_RESET_COMPLETE 35U
#define BRCMF_E_IF 54U
#define BRCMF_E_ESCAN_RESULT 69U
#define BRCMF_EVENT_MSG_LINK 0x01U
#define BRCMF_E_STATUS_SUCCESS 0U
#define BRCMF_E_STATUS_ERROR 16U

/* watermark expressed in number of words */
#define DEFAULT_F2_WATERMARK    0x8
#define CY_4373_F2_WATERMARK    0x40
#define CY_4373_F1_MESBUSYCTRL  (CY_4373_F2_WATERMARK | SBSDIO_MESBUSYCTRL_ENAB)
#define CY_43012_F2_WATERMARK    0x60
#define CY_43012_MES_WATERMARK  0x50
#define CY_43012_MESBUSYCTRL    (CY_43012_MES_WATERMARK | \
                 SBSDIO_MESBUSYCTRL_ENAB)
#define CY_4339_F2_WATERMARK    48
#define CY_4339_MES_WATERMARK   80
#define CY_4339_MESBUSYCTRL (CY_4339_MES_WATERMARK | \
                 SBSDIO_MESBUSYCTRL_ENAB)
#define CY_43455_F2_WATERMARK   0x60
#define CY_43455_MES_WATERMARK  0x50
#define CY_43455_MESBUSYCTRL    (CY_43455_MES_WATERMARK | \
                 SBSDIO_MESBUSYCTRL_ENAB)
#define CY_435X_F2_WATERMARK    0x40
#define CY_435X_F1_MESBUSYCTRL  (CY_435X_F2_WATERMARK | \
                 SBSDIO_MESBUSYCTRL_ENAB)

/* SOC Interconnect types (aka chip types) */
#define SOCI_SB     0
#define SOCI_AI     1

/* PL-368 DMP definitions */
#define DMP_DESC_TYPE_MSK   0x0000000F
#define  DMP_DESC_EMPTY     0x00000000
#define  DMP_DESC_VALID     0x00000001
#define  DMP_DESC_COMPONENT 0x00000001
#define  DMP_DESC_MASTER_PORT   0x00000003
#define  DMP_DESC_ADDRESS   0x00000005
#define  DMP_DESC_ADDRSIZE_GT32 0x00000008
#define  DMP_DESC_EOT       0x0000000F

#define DMP_COMP_DESIGNER   0xFFF00000
#define DMP_COMP_DESIGNER_S 20
#define DMP_COMP_PARTNUM    0x000FFF00
#define DMP_COMP_PARTNUM_S  8
#define DMP_COMP_CLASS      0x000000F0
#define DMP_COMP_CLASS_S    4
#define DMP_COMP_REVISION   0xFF000000
#define DMP_COMP_REVISION_S 24
#define DMP_COMP_NUM_SWRAP  0x00F80000
#define DMP_COMP_NUM_SWRAP_S    19
#define DMP_COMP_NUM_MWRAP  0x0007C000
#define DMP_COMP_NUM_MWRAP_S    14
#define DMP_COMP_NUM_SPORT  0x00003E00
#define DMP_COMP_NUM_SPORT_S    9
#define DMP_COMP_NUM_MPORT  0x000001F0
#define DMP_COMP_NUM_MPORT_S    4

#define DMP_MASTER_PORT_UID 0x0000FF00
#define DMP_MASTER_PORT_UID_S   8
#define DMP_MASTER_PORT_NUM 0x000000F0
#define DMP_MASTER_PORT_NUM_S   4

#define DMP_SLAVE_ADDR_BASE 0xFFFFF000
#define DMP_SLAVE_ADDR_BASE_S   12
#define DMP_SLAVE_PORT_NUM  0x00000F00
#define DMP_SLAVE_PORT_NUM_S    8
#define DMP_SLAVE_TYPE      0x000000C0
#define DMP_SLAVE_TYPE_S    6
#define  DMP_SLAVE_TYPE_SLAVE   0
#define  DMP_SLAVE_TYPE_BRIDGE  1
#define  DMP_SLAVE_TYPE_SWRAP   2
#define  DMP_SLAVE_TYPE_MWRAP   3
#define DMP_SLAVE_SIZE_TYPE 0x00000030
#define DMP_SLAVE_SIZE_TYPE_S   4
#define  DMP_SLAVE_SIZE_4K  0
#define  DMP_SLAVE_SIZE_8K  1
#define  DMP_SLAVE_SIZE_16K 2
#define  DMP_SLAVE_SIZE_DESC    3

/* EROM CompIdentB */
#define CIB_REV_MASK        0xff000000
#define CIB_REV_SHIFT       24

/* ARM CR4 core specific control flag bits */
#define ARMCR4_BCMA_IOCTL_CPUHALT   0x0020

/* D11 core specific control flag bits */
#define D11_BCMA_IOCTL_PHYCLOCKEN   0x0004
#define D11_BCMA_IOCTL_PHYRESET     0x0008

/* chip core base & ramsize */
/* bcm4329 */
/* SDIO device core, ID 0x829 */
#define BCM4329_CORE_BUS_BASE       0x18011000
/* internal memory core, ID 0x80e */
#define BCM4329_CORE_SOCRAM_BASE    0x18003000
/* ARM Cortex M3 core, ID 0x82a */
#define BCM4329_CORE_ARM_BASE       0x18002000

/* Max possibly supported memory size (limited by IO mapped memory) */
#define BRCMF_CHIP_MAX_MEMSIZE      (4 * 1024 * 1024)

#define CORE_SB(base, field) \
        (base + SBCONFIGOFF + offsetof(struct sbconfig, field))
#define SBCOREREV(sbidh) \
    ((((sbidh) & SSB_IDHIGH_RCHI) >> SSB_IDHIGH_RCHI_SHIFT) | \
      ((sbidh) & SSB_IDHIGH_RCLO))


/* SBSDIO_DEVICE_CTL */

/* 1: device will assert busy signal when receiving CMD53 */
#define SBSDIO_DEVCTL_SETBUSY       0x01
/* 1: assertion of sdio interrupt is synchronous to the sdio clock */
#define SBSDIO_DEVCTL_SPI_INTR_SYNC 0x02
/* 1: mask all interrupts to host except the chipActive (rev 8) */
#define SBSDIO_DEVCTL_CA_INT_ONLY   0x04
/* 1: isolate internal sdio signals, put external pads in tri-state; requires
 * sdio bus power cycle to clear (rev 9) */
#define SBSDIO_DEVCTL_PADS_ISO      0x08
/* 1: enable F2 Watermark */
#define SBSDIO_DEVCTL_F2WM_ENAB     0x10
/* Force SD->SB reset mapping (rev 11) */
#define SBSDIO_DEVCTL_SB_RST_CTL    0x30
/*   Determined by CoreControl bit */
#define SBSDIO_DEVCTL_RST_CORECTL   0x00
/*   Force backplane reset */
#define SBSDIO_DEVCTL_RST_BPRESET   0x10
/*   Force no backplane reset */
#define SBSDIO_DEVCTL_RST_NOBPRESET 0x20


/* SDIO function 1 register CHIPCLKCSR */
/* Force ALP request to backplane */
#define SBSDIO_FORCE_ALP        0x01
/* Force HT request to backplane */
#define SBSDIO_FORCE_HT         0x02
/* Force ILP request to backplane */
#define SBSDIO_FORCE_ILP        0x04
/* Make ALP ready (power up xtal) */
#define SBSDIO_ALP_AVAIL_REQ        0x08
/* Make HT ready (power up PLL) */
#define SBSDIO_HT_AVAIL_REQ     0x10
/* Squelch clock requests from HW */
#define SBSDIO_FORCE_HW_CLKREQ_OFF  0x20
/* Status: ALP is ready */
#define SBSDIO_ALP_AVAIL        0x40
/* Status: HT is ready */
#define SBSDIO_HT_AVAIL         0x80
#define SBSDIO_CSR_MASK         0x1F
#define BRCMF_INIT_CLKCTL1  (SBSDIO_FORCE_HW_CLKREQ_OFF |   \
                    SBSDIO_ALP_AVAIL_REQ)
#define SBSDIO_AVBITS       (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL)

#define SDIOD_DRVSTR_KEY(chip, pmu)     (((unsigned int)(chip) << 16) | (pmu))
#define SBSDIO_ALPAV(regval)    ((regval) & SBSDIO_AVBITS)
#define SBSDIO_HTAV(regval) (((regval) & SBSDIO_AVBITS) == SBSDIO_AVBITS)
#define SBSDIO_ALPONLY(regval)  (SBSDIO_ALPAV(regval) && !SBSDIO_HTAV(regval))
#define SBSDIO_CLKAV(regval, alponly) \
    (SBSDIO_ALPAV(regval) && (alponly ? 1 : SBSDIO_HTAV(regval)))


/* intstatus */
#define I_SMB_SW0	(1 << 0)	/* To SB Mail S/W interrupt 0 */
#define I_SMB_SW1	(1 << 1)	/* To SB Mail S/W interrupt 1 */
#define I_SMB_SW2	(1 << 2)	/* To SB Mail S/W interrupt 2 */
#define I_SMB_SW3	(1 << 3)	/* To SB Mail S/W interrupt 3 */
#define I_SMB_SW_MASK	0x0000000f	/* To SB Mail S/W interrupts mask */
#define I_SMB_SW_SHIFT	0	/* To SB Mail S/W interrupts shift */
#define I_HMB_SW0	(1 << 4)	/* To Host Mail S/W interrupt 0 */
#define I_HMB_SW1	(1 << 5)	/* To Host Mail S/W interrupt 1 */
#define I_HMB_SW2	(1 << 6)	/* To Host Mail S/W interrupt 2 */
#define I_HMB_SW3	(1 << 7)	/* To Host Mail S/W interrupt 3 */
#define I_HMB_SW_MASK	0x000000f0	/* To Host Mail S/W interrupts mask */
#define I_HMB_SW_SHIFT	4	/* To Host Mail S/W interrupts shift */
#define I_WR_OOSYNC	(1 << 8)	/* Write Frame Out Of Sync */
#define I_RD_OOSYNC	(1 << 9)	/* Read Frame Out Of Sync */
#define	I_PC		(1 << 10)	/* descriptor error */
#define	I_PD		(1 << 11)	/* data error */
#define	I_DE		(1 << 12)	/* Descriptor protocol Error */
#define	I_RU		(1 << 13)	/* Receive descriptor Underflow */
#define	I_RO		(1 << 14)	/* Receive fifo Overflow */
#define	I_XU		(1 << 15)	/* Transmit fifo Underflow */
#define	I_RI		(1 << 16)	/* Receive Interrupt */
#define I_BUSPWR	(1 << 17)	/* SDIO Bus Power Change (rev 9) */
#define I_XMTDATA_AVAIL (1 << 23)	/* bits in fifo */
#define	I_XI		(1 << 24)	/* Transmit Interrupt */
#define I_RF_TERM	(1 << 25)	/* Read Frame Terminate */
#define I_WF_TERM	(1 << 26)	/* Write Frame Terminate */
#define I_PCMCIA_XU	(1 << 27)	/* PCMCIA Transmit FIFO Underflow */
#define I_SBINT		(1 << 28)	/* sbintstatus Interrupt */
#define I_CHIPACTIVE	(1 << 29)	/* chip from doze to active state */
#define I_SRESET	(1 << 30)	/* CCCR RES interrupt */
#define I_IOE2		(1U << 31)	/* CCCR IOE2 Bit Changed */
#define	I_ERRORS	(I_PC | I_PD | I_DE | I_RU | I_RO | I_XU)
#define I_DMA		(I_RI | I_XI | I_ERRORS)

#define SDPCM_HWHDR_LEN         4
#define SDPCM_HWEXT_LEN         8
#define SDPCM_SWHDR_LEN         8
#define SDPCM_HDRLEN            (SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN)
/* software header */
#define SDPCM_SEQ_MASK          0x000000ff
#define SDPCM_SEQ_WRAP          256
#define SDPCM_CHANNEL_MASK      0x00000f00
#define SDPCM_CHANNEL_SHIFT     8
#define SDPCM_CONTROL_CHANNEL       0   /* Control */
#define SDPCM_EVENT_CHANNEL     1   /* Asyc Event Indication */
#define SDPCM_DATA_CHANNEL      2   /* Data Xmit/Recv */
#define SDPCM_GLOM_CHANNEL      3   /* Coalesced packets */
#define SDPCM_TEST_CHANNEL      15  /* Test/debug packets */
#define SDPCM_GLOMDESC(p)       (((uint8_t *)p)[1] & 0x80)
#define SDPCM_NEXTLEN_MASK      0x00ff0000
#define SDPCM_NEXTLEN_SHIFT     16
#define SDPCM_DOFFSET_MASK      0xff000000
#define SDPCM_DOFFSET_SHIFT     24
#define SDPCM_FCMASK_MASK       0x000000ff
#define SDPCM_WINDOW_MASK       0x0000ff00
#define SDPCM_WINDOW_SHIFT      8

#define RETRYCHAN(chan) ((chan) == SDPCM_EVENT_CHANNEL)

/* Current protocol version */
#define SDPCM_PROT_VERSION  4
/* tosbmailboxdata */
#define SMB_DATA_VERSION_SHIFT  16  /* host protocol version */

/* SDIO device register access interface */
/* Accessors for SDIO Function 0 */
#define brcmf_sdiod_func0_rb(addr, r) \
    sdio_readb(0, (addr), (r))

#define brcmf_sdiod_func0_wb(addr, v, ret) \
    sdio_writeb(0, (v), (addr), (ret))

/* Accessors for SDIO Function 1 */
#define brcmf_sdiod_readb(addr, r) \
    sdio_readb(1, (addr), (r))

#define brcmf_sdiod_writeb(addr, v, ret) \
    sdio_writeb(1, (v), (addr), (ret))

enum brcmf_sdio_frmtype {
    BRCMF_SDIO_FT_NORMAL,
    BRCMF_SDIO_FT_SUPER,
    BRCMF_SDIO_FT_SUB,
};

struct brcmf_sdio_hdrinfo {
    uint8_t seq_num;
    uint8_t channel;
    uint16_t len;
    uint16_t len_left;
    uint16_t len_nxtfrm;
    uint8_t dat_offset;
    bool lastfrm;
    uint16_t tail_pad;
};

enum WL_STATE{
    IDLE,
    SCANNING,
    CONNECTING,
    CONNECTED,
    DISCONNECTED
};
struct brcmf_dev{
    struct brcmf_chip *ci;
    struct brcmf_core *sdio_core;
    struct brcmf_core *cc_core;
    int clkstate;
    bool alp_only;
    uint32_t sbwad;
    uint32_t console_addr;

    uint8_t *hdrbuf;     /* buffer for handling rx frame */
    uint8_t *rxhdr;      /* Header of current rx frame (in hdrbuf) */
    uint32_t rx_seq;
    uint32_t rxskip;
    uint32_t rxskip_usec;   /* timestamp when rxskip was set */
    uint32_t tx_starve_usec; /* timestamp when TX credits first exhausted */
    bool tx_starving;        /* true when credits exhausted with queued data */

    uint32_t hostintmask;
    uint32_t intstatus;
    uint32_t fcstate;
    bool dpc_triggered;
    bool rxpending;
    uint8_t *ctrl_frame_buf;
    uint32_t ctrl_frame_len;
    int ctrl_frame_stat;
    int ctrl_frame_err;
    uint8_t flowcontrol; /* per prio flow control bitmask */
    uint8_t tx_seq;      /* Transmit sequence number (next) */
    uint8_t tx_max;      /* Maximum transmit sequence allowed */
    uint rxbound;       /* Rx frames to read before resched */
    uint txbound;       /* Tx frames to send before resched */
    
    int blocksize;
    int roundup;
    struct brcmf_sdio_hdrinfo cur_read;
    struct sk_buff *glomd;
    uint16_t head_align;     /* buffer pointer alignment */
    uint16_t sgentry_align;  /* scatter-gather buffer alignment */

    int rxlen;
    int rxdoff;
    uint8_t* rxctl;

    queue_buffer_t *rx_queue;
    queue_buffer_t *tx_queue;


    bool scan_results_ready;
    bool scan_mpc_off;
    /* set from event/DPC context, actioned by the worker: restore mpc
       without issuing a dcmd from inside readframes (a dcmd spins a nested
       DPC that would corrupt the live cur_read of the outer pass) */
    bool mpc_restore_pending;
    uint32_t scan_count;
    uint32_t scan_cache_ms;   /* kernel_tic_ms of last SCAN_COMPLETE (cache freshness) */
    volatile uint32_t pending_cmd; /* BRCMF_CMD_* queued by net_dev_cmd, run by worker */
    char cmd_ssid[32];
    char cmd_passwd[65];
    int pending_cmd_err;      /* firmware result of the last executed queued cmd */
    int priority;
    char ssid[32];
    struct {
        char ssid[33];
        uint8_t bssid[6];
        int16_t rssi;
        uint8_t channel;
        char type[16];
        char auth[32];
        char cipher[24];
    } scan_cache[BRCMF_SCAN_CACHE_MAX];
    uint32_t rx_queue_drops;
    uint32_t tx_queue_drops;
    uint32_t bc_drops;           /* broadcast storm drops */
    uint32_t bc_window_start_ms; /* broadcast rate-limit window start */
    uint32_t bc_window_count;    /* broadcast frames admitted in window */
    uint32_t arp_drops;           /* ARP flood drops */
    uint32_t arp_window_start_ms; /* ARP rate-limit window start */
    uint32_t arp_window_count;    /* ARP broadcasts admitted in window */
    uint32_t rx_fail_count;
    uint32_t tx_fail_count;
    uint32_t recovery_count;
    uint32_t rx_last_dequeue_ms;
    uint32_t rx_last_reader_kick_ms;
    bool rx_queue_blocked;
    bool tx_queue_blocked;
    uint32_t manual_connect_until_ms;
    uint32_t state_since_ms;
    uint32_t rxpending_since_ms;   /* when rxpending was set without frame reads */
    uint32_t last_rx_success_ms;   /* last successful SDIO frame read */
    uint32_t last_tx_success_ms;   /* last frame actually put on the air */
    uint32_t scan_cmd_fail_streak; /* consecutive scan cmd errors (dead fw) */
    uint32_t recovery_streak;      /* link resets since last successful join */
    uint32_t self_disassoc_ms;     /* when we tore down our own link (AP switch) */
    int init_error;
    bool init_failed;
    int last_error;
    uint32_t last_event_type;
    uint32_t last_event_status;
    uint32_t last_event_reason;
    char last_reason[64];
    enum WL_STATE  state;
};

struct brcmf_dev *bus =  NULL;

/* Last network manually selected by the user (dev-cmd connect). Persists
 * across chip restarts (process lifetime) so auto network selection keeps
 * preferring it instead of silently falling back to the configured default
 * after a failed attempt or a watchdog restart. Replaced only by a newer
 * manual connect. */
static char brcm_manual_ssid[32];
static char brcm_manual_pmk[65];
static char brcm_manual_passwd[65]; /* raw user input: passphrase or 64-hex pmk */
extern vdevice_t* _wland_dev;
#define dev _wland_dev
static pthread_mutex_t brcm_dpc_mutex;
static pthread_mutex_t brcm_ctrl_mutex;
static bool brcm_sync_inited;
static pthread_t brcm_dpc_owner;
static int brcm_dpc_depth;
static bool brcm_dpc_owner_valid;
static uint32_t brcm_dpc_last_usec;
/*
 * SDIO pump diagnostics. These exist so "wland state" can show where the
 * pump's bus time actually goes -- control-plane accesses versus payload
 * frames -- which a throughput number alone cannot answer. Written from the
 * worker/DPC thread, read from the dev-cmd IPC handler; plain uint32 with no
 * lock, so a stale or torn read is possible and irrelevant.
 */
struct brcmf_pump_stat {
    uint32_t dpc_rounds;    /* brcmf_sdio_dpc_ex() entries */
    uint32_t intr_reads;    /* func1 intstatus read+write pairs issued */
    uint32_t intr_skips;    /* DPC rounds that skipped that pair */
    uint32_t cardirq_hits;  /* free MMIO DAT1 latch answered "pending" */
    uint32_t func0_probes;  /* func0 CMD52 SDIO_CCCR_INTx probes issued */
    uint32_t rx_frames;     /* frames accepted into rx_queue */
    uint32_t tx_frames;     /* frames handed to the firmware */
    uint32_t rd_wakeups;    /* vfs_wakeup(VFS_EVT_RD) calls */
    uint32_t last_intr_read_ms;
};
static struct brcmf_pump_stat brcmf_stat;
static void brcmf_sdio_dpc(void);
static void brcmf_sdio_dpc_ex(bool read_intr);
static void brcmf_scan_set_mpc(bool enable);
static inline void brcm_wakeup_dev(int evt);
static void brcmf_set_init_failed(int err);
static void brcmf_scan_cache_clear(void);
static void brcmf_probe_cleanup(void);
static void *brcm_worker_main(void *p);
static bool brcmf_is_hex_string(const char *s, size_t len);
static const char *brcmf_state_name(enum WL_STATE state);
static void brcmf_format_hwaddr(const uint8_t *addr, char *out, size_t out_len);
static bool brcmf_find_best_scan_cache_locked(const char *ssid, uint32_t *match_idx);
static bool brcmf_manual_connect_guard_active(uint32_t now_ms);

static void brcmf_sync_init(void)
{
    if (brcm_sync_inited)
        return;

    pthread_mutex_init(&brcm_dpc_mutex, NULL);
    pthread_mutex_init(&brcm_ctrl_mutex, NULL);
    brcmf_cmd_init();
    brcm_sync_inited = true;
}

static bool brcmf_same_thread(pthread_t a, pthread_t b)
{
    return memcmp(&a, &b, sizeof(pthread_t)) == 0;
}

static void brcmf_dpc_enter(void)
{
    pthread_t self = pthread_self();

    if (brcm_dpc_owner_valid && brcmf_same_thread(brcm_dpc_owner, self)) {
        brcm_dpc_depth++;
        return;
    }

    pthread_mutex_lock(&brcm_dpc_mutex);
    brcm_dpc_owner = self;
    brcm_dpc_depth = 1;
    brcm_dpc_owner_valid = true;
}

static void brcmf_dpc_leave(void)
{
    if (!brcm_dpc_owner_valid)
        return;

    if (--brcm_dpc_depth > 0)
        return;

    brcm_dpc_owner_valid = false;
    pthread_mutex_unlock(&brcm_dpc_mutex);
}

static uint32_t brcmf_now_usec(void)
{
    struct timeval tv;

    if (gettimeofday(&tv, NULL) != 0)
        return 0;

    return (uint32_t)(((uint64_t)(uint32_t)tv.tv_sec * 1000000ULL) +
            (uint64_t)(uint32_t)tv.tv_usec);
}

static uint32_t brcmf_diag_last_dpc_usec(void)
{
    return brcm_dpc_last_usec;
}

static uint32_t brcmf_elapsed_usec(uint32_t start_usec, uint32_t now_usec)
{
    return now_usec - start_usec;
}

static void brcmf_queue_reset(queue_buffer_t *queue)
{
    if (!queue)
        return;
    /* Goes through the locked API: producers/consumers on other
     * threads may be mid-push/pop when a disconnect flushes queues. */
    queue_buffer_reset(queue);
}

static void brcmf_flush_data_queues(void)
{
    if (!bus)
        return;
    brcmf_queue_reset(bus->rx_queue);
    brcmf_queue_reset(bus->tx_queue);
}

static void brcmf_note_queue_drop(const char *name, uint32_t drops, int depth)
{
    int state = bus ? (int)bus->state : -1;

    if (drops == 1 || (drops % BRCMF_QUEUE_DROP_LOG_STEP) == 0)
        brcm_log("%s overflow: drops=%u depth=%d state=%d\n",
                name, drops, depth, state);
}

static bool brcmf_eth_is_broadcast(const uint8_t *addr)
{
    int i;

    for (i = 0; i < 6; i++) {
        if (addr[i] != 0xff)
            return false;
    }
    return true;
}

static bool brcmf_eth_is_local(const uint8_t *addr)
{
    uint8_t mac[6];

    memset(mac, 0, sizeof(mac));
    get_ethaddr((char *)mac);
    return memcmp(addr, mac, sizeof(mac)) == 0;
}

static bool brcmf_eth_is_dhcp(const uint8_t *data, int len);
static bool brcmf_eth_is_tcp_ack(const uint8_t *data, int len);

static bool brcmf_eth_is_critical(const uint8_t *data, int len)
{
    uint32_t proto;

    if (!data || len < 14)
        return false;

    proto = (uint32_t)(((uint32_t)data[12] << 8) | (uint32_t)data[13]);
    return proto == ETH_P_ARP || brcmf_eth_is_dhcp(data, len) ||
        brcmf_eth_is_tcp_ack(data, len);
}

static bool brcmf_eth_is_dhcp(const uint8_t *data, int len)
{
    uint32_t ihl;
    uint16_t frag;
    uint16_t src_port;
    uint16_t dst_port;

    if (!data || len < 14 + 20 + 8)
        return false;
    if (data[12] != 0x08 || data[13] != 0x00)
        return false;
    if ((data[14] >> 4) != 4)
        return false;

    ihl = (uint32_t)(data[14] & 0x0f) * 4U;
    if (ihl < 20 || len < (int)(14 + ihl + 8))
        return false;
    if (data[23] != 17)
        return false;

    frag = (uint16_t)(((uint16_t)data[20] << 8) | data[21]);
    if ((frag & 0x3fffU) != 0)
        return false;

    src_port = (uint16_t)(((uint16_t)data[14 + ihl] << 8) |
            data[14 + ihl + 1]);
    dst_port = (uint16_t)(((uint16_t)data[14 + ihl + 2] << 8) |
            data[14 + ihl + 3]);
    return src_port == 67 && dst_port == 68;
}

static bool brcmf_eth_is_tcp_ack(const uint8_t *data, int len)
{
    uint32_t ihl;
    uint32_t thl;
    uint16_t frag;
    uint16_t total_len;
    uint8_t flags;
    int tcp_payload;

    if (!data || len < 14 + 20 + 20)
        return false;
    if (data[12] != 0x08 || data[13] != 0x00)
        return false;
    if ((data[14] >> 4) != 4)
        return false;

    ihl = (uint32_t)(data[14] & 0x0f) * 4U;
    if (ihl < 20 || len < (int)(14 + ihl + 20))
        return false;
    if (data[23] != 6)
        return false;

    frag = (uint16_t)(((uint16_t)data[20] << 8) | data[21]);
    if ((frag & 0x3fffU) != 0)
        return false;

    total_len = (uint16_t)(((uint16_t)data[16] << 8) | data[17]);
    if (total_len < (uint16_t)(ihl + 20))
        return false;

    thl = (uint32_t)(data[14 + ihl + 12] >> 4) * 4U;
    if (thl < 20 || total_len < (uint16_t)(ihl + thl))
        return false;

    flags = data[14 + ihl + 13];
    if (flags != 0x10)
        return false;

    tcp_payload = (int)total_len - (int)ihl - (int)thl;
    return tcp_payload == 0;
}

static bool brcmf_should_drop_rx_packet(const uint8_t *data, int len, int depth)
{
    uint32_t now_ms;
    uint32_t stalled_ms;
    uint32_t proto = 0;
    bool is_bc;
    bool is_mc;
    bool is_arp;
    bool is_dhcp;

    if (!bus || !data || len < 14)
        return false;

    proto = (uint32_t)(((uint32_t)data[12] << 8) | (uint32_t)data[13]);
    is_bc = brcmf_eth_is_broadcast(data);
    is_mc = (!is_bc && (data[0] & 0x01)) != 0;
    is_arp = (proto == ETH_P_ARP);
    is_dhcp = brcmf_eth_is_dhcp(data, len);

    if (bus->state == CONNECTED) {
        if (!is_bc && !is_mc && !brcmf_eth_is_local(data)) {
            return true;
        }
        if (proto == ETH_P_IPV6 || is_mc) {
            return true;
        }
        /*
         * Broadcast frames are admitted unconditionally by the checks
         * above, so rate-limit them here. Without this cap a broadcast
         * storm monopolises the RX queue and starves unicast traffic
         * (TCP data/ACKs, ARP replies addressed to us), which wedges
         * the link even though the driver stays "connected".
         * ARP gets its own (higher) ceiling instead of a full exemption:
         * an ARP flood would otherwise sail through and starve the queue
         * exactly like plain broadcast noise.
         */
        if (is_bc && is_arp) {
            now_ms = kernel_tic_ms(0);
            if ((now_ms - bus->arp_window_start_ms) >= BRCMF_BC_LIMIT_WINDOW_MS) {
                bus->arp_window_start_ms = now_ms;
                bus->arp_window_count = 0;
            }
            if (bus->arp_window_count >= BRCMF_ARP_LIMIT_MAX_PKTS) {
                bus->arp_drops++;
                if (bus->arp_drops == 1 ||
                    (bus->arp_drops % BRCMF_QUEUE_DROP_LOG_STEP) == 0)
                    brcm_log("arp flood drop: total=%u depth=%d\n",
                            bus->arp_drops, depth);
                return true;
            }
            bus->arp_window_count++;
        } else if (is_bc && !is_dhcp) {
            now_ms = kernel_tic_ms(0);
            if ((now_ms - bus->bc_window_start_ms) >= BRCMF_BC_LIMIT_WINDOW_MS) {
                bus->bc_window_start_ms = now_ms;
                bus->bc_window_count = 0;
            }
            if (bus->bc_window_count >= BRCMF_BC_LIMIT_MAX_PKTS) {
                bus->bc_drops++;
                if (bus->bc_drops == 1 ||
                    (bus->bc_drops % BRCMF_QUEUE_DROP_LOG_STEP) == 0)
                    brcm_log("broadcast storm drop: total=%u depth=%d\n",
                            bus->bc_drops, depth);
                return true;
            }
            bus->bc_window_count++;
        }
    }

    if (depth < BRCMF_RX_DROP_PRESSURE_DEPTH)
        return false;

    now_ms = kernel_tic_ms(0);
    stalled_ms = now_ms - bus->rx_last_dequeue_ms;
    if (stalled_ms < BRCMF_RX_DROP_STALL_MS)
        return false;

    /*
     * Consumer stalled with a backed-up queue: drop the dispensable
     * traffic first. Previously broadcast IP/ARP frames were exempt
     * here, so a storm kept the queue permanently full of broadcasts
     * and unicast frames for us were dropped on push instead.
     */
    /*
     * Keep ARP even under queue pressure: new inbound ping/tcp connections
     * depend on broadcast ARP resolution first, while outbound traffic can
     * continue using peers that already learned our MAC from recent egress.
     * Dropping ARP here makes the link look half-alive on raspix: ping out
     * still works, but fresh inbound reachability and accept() appear dead.
     * DHCP is equally important during association: broadcast OFFER/ACK
     * packets are sparse but time critical, and losing them strands the
     * interface in CONNECTED-without-IP while broadcast traffic keeps
     * hammering the driver.
     */
    if (is_arp || is_dhcp)
        return false;

    if (is_bc || is_mc || proto == ETH_P_IPV6)
        return true;

    /* Keep unicast IP/ARP (and anything else addressed to us): give the
     * consumer a chance to recover with the traffic that matters. */
    return false;
}

static int brcmf_rx_queue_push_critical(queue_buffer_t *qbuf, uint8_t *buf,
        int size, bool *evicted)
{
    buf_t *dst = NULL;
    int ret = 0;

    if (evicted)
        *evicted = false;
    /* Same admission rules as queue_buffer_push: no empty entries, no
     * silent truncation of oversize frames. */
    if (!qbuf || !buf || size <= 0 || size > qbuf->bsize)
        return 0;

    pthread_mutex_lock(&qbuf->lock);
    if (qbuf->push_idx - qbuf->pop_idx >= qbuf->qsize) {
        int idx = qbuf->pop_idx % qbuf->qsize;
        buf_t *oldest = &qbuf->bufs[idx];

        /*
         * Keep already-queued ARP/DHCP frames ahead of the newcomer. The
         * reserve only exists so a storm of low-value traffic cannot starve
         * the control packets that bring the interface up.
         */
        if (oldest->size > 0 && brcmf_eth_is_critical(oldest->data, oldest->size)) {
            pthread_mutex_unlock(&qbuf->lock);
            return 0;
        }
        qbuf->pop_idx++;
        if (qbuf->push_idx >= qbuf->qsize && qbuf->pop_idx >= qbuf->qsize) {
            qbuf->push_idx -= qbuf->qsize;
            qbuf->pop_idx -= qbuf->qsize;
        }
        if (evicted)
            *evicted = true;
    }

    if (qbuf->push_idx - qbuf->pop_idx < qbuf->qsize) {
        int idx = qbuf->push_idx % qbuf->qsize;
        dst = &qbuf->bufs[idx];
    }

    if (dst) {
        memcpy(dst->data, buf, size);
        dst->size = size;
        qbuf->push_idx++;
        ret = size;
    }
    pthread_mutex_unlock(&qbuf->lock);
    return ret;
}

static void brcmf_rx_queue_pause_reads(void)
{
    if (!bus || !bus->rx_queue || bus->rx_queue_blocked)
        return;

    bus->rx_queue_blocked = true;
    bus->rxpending_since_ms = 0;
    brcm_wakeup_dev(VFS_EVT_RD);
}

static int brcmf_rx_queue_pause_depth(void)
{
    int reserve;

    if (!bus || !bus->rx_queue)
        return 0;

    reserve = bus->rxbound;
    if (reserve < BRCMF_RX_QUEUE_INFLIGHT_RESERVE_MIN)
        reserve = BRCMF_RX_QUEUE_INFLIGHT_RESERVE_MIN;
    if (reserve >= bus->rx_queue->qsize)
        reserve = bus->rx_queue->qsize - 1;

    return bus->rx_queue->qsize - reserve;
}

static uint brcmf_rx_queue_read_budget(uint maxframes)
{
    int depth;
    int free_slots;

    if (!bus || !bus->rx_queue || maxframes == 0)
        return 0;

    depth = queue_buffer_check(bus->rx_queue);
    free_slots = bus->rx_queue->qsize - depth;
    if (free_slots <= 0) {
        brcmf_rx_queue_pause_reads();
        return 0;
    }

    if ((int)maxframes > free_slots)
        return (uint)free_slots;
    return maxframes;
}

static bool brcmf_rx_queue_resume_reads_if_room(void)
{
    int depth;

    if (!bus || !bus->rx_queue || !bus->rx_queue_blocked)
        return false;

    depth = queue_buffer_check(bus->rx_queue);
    if (depth > BRCMF_RX_QUEUE_LOW_WATERMARK)
        return false;

    bus->rx_queue_blocked = false;
    return true;
}

static bool brcmf_tx_queue_resume_writes_if_room(void)
{
    int depth;

    if (!bus || !bus->tx_queue || !bus->tx_queue_blocked)
        return false;
    if (bus->fcstate)
        return false;

    depth = queue_buffer_check(bus->tx_queue);
    if (depth > BRCMF_TX_QUEUE_LOW_WATERMARK)
        return false;

    bus->tx_queue_blocked = false;
    return true;
}

static bool brcmf_tx_queue_should_block_writes(void)
{
    int depth;

    if (!bus || !bus->tx_queue)
        return true;
    if (bus->fcstate)
        return true;

    if (bus->tx_queue_blocked)
        return !brcmf_tx_queue_resume_writes_if_room();

    depth = queue_buffer_check(bus->tx_queue);
    if (depth < BRCMF_TX_QUEUE_HIGH_WATERMARK)
        return false;

    bus->tx_queue_blocked = true;
    return true;
}

static bool brcmf_rx_queue_should_pause(void)
{
    int depth;
    int pause_depth;

    if (!bus || !bus->rx_queue)
        return false;

    if (bus->rx_queue_blocked)
        return !brcmf_rx_queue_resume_reads_if_room();

    pause_depth = brcmf_rx_queue_pause_depth();
    depth = queue_buffer_check(bus->rx_queue);
    if (depth < pause_depth)
        return false;

    brcmf_rx_queue_pause_reads();
    return true;
}

static void brcmf_maybe_kick_reader(void)
{
    uint32_t now_ms;
    uint32_t stalled_ms;
    int depth;

    if (!bus || bus->state != CONNECTED)
        return;

    depth = queue_buffer_check(bus->rx_queue);
    if (depth <= 0)
        return;

    now_ms = kernel_tic_ms(0);
    stalled_ms = now_ms - bus->rx_last_dequeue_ms;
    if (stalled_ms < BRCMF_RX_READER_KICK_STALL_MS)
        return;

    if ((now_ms - bus->rx_last_reader_kick_ms) <
            BRCMF_RX_READER_KICK_INTERVAL_MS)
        return;

    bus->rx_last_reader_kick_ms = now_ms;
    brcm_wakeup_dev(VFS_EVT_RD);
}

static void brcmf_reset_runtime_state(bool flush_queues)
{
    if (!bus)
        return;

    bus->scan_results_ready = false;
    bus->scan_mpc_off = false;
    bus->rxpending = false;
    bus->rxskip = false;
    bus->cur_read.len = 0;
    bus->ctrl_frame_stat = false;
    bus->ctrl_frame_err = 0;
    bus->fcstate = 0;
    bus->intstatus = 0;
    bus->tx_starving = false;
    bus->tx_starve_usec = 0;
    bus->state_since_ms = kernel_tic_ms(0);
    bus->rx_queue_blocked = false;
    bus->tx_queue_blocked = false;
    bus->rxpending_since_ms = 0;
    bus->last_rx_success_ms = kernel_tic_ms(0);
    bus->last_tx_success_ms = kernel_tic_ms(0);
    if (flush_queues)
        brcmf_flush_data_queues();
}

static void brcmf_mark_connected(void)
{
    if (!bus)
        return;

    /* A stray LINK UP after a link reset (firmware flapping while the
     * worker already fell back to scan) must not resurrect a bogus
     * "connected" state with no ssid: that state gates off the periodic
     * scan/auto-connect recovery and leaves the driver dead forever.
     * Only a real join (CONNECTING) or a live session (roam re-assert)
     * may take this path. */
    if (bus->state != CONNECTING && bus->state != CONNECTED)
        return;

    bus->state = CONNECTED;
    bus->last_error = 0;
    bus->last_event_type = 0;
    bus->last_event_status = 0;
    bus->last_event_reason = 0;
    bus->manual_connect_until_ms = 0;
    bus->recovery_streak = 0;
    bus->self_disassoc_ms = 0;
    bus->state_since_ms = kernel_tic_ms(0);
    snprintf(bus->last_reason, sizeof(bus->last_reason), "%s", "connected");
    bus->rx_fail_count = 0;
    bus->tx_fail_count = 0;
    /* event context: defer the mpc dcmd to the worker (mpc_restore_pending) */
    bus->mpc_restore_pending = true;
    /* persist the successfully joined network into /etc/wlan/network.json
       (existing entries only get their password updated, no duplicates);
       only for a manual connect -- auto-connects already come from the
       config file */
    if (brcm_manual_passwd[0] != '\0' && bus->ssid[0] != '\0' &&
            brcm_manual_ssid[0] != '\0' &&
            strcmp(bus->ssid, brcm_manual_ssid) == 0)
        config_save_network(bus->ssid, brcm_manual_passwd);
    brcm_wakeup_dev(VFS_EVT_WR);
}

static void brcmf_mark_disconnected(const char *reason,
        uint32_t event_type, uint32_t event_status, uint32_t event_reason)
{
    bool was_connected;

    if (!bus)
        return;

    was_connected = (bus->state == CONNECTED || bus->state == CONNECTING);
    bus->recovery_count++;
    bus->recovery_streak++;
    bus->state = DISCONNECTED;
    bus->last_error = -(int)event_status;
    bus->last_event_type = event_type;
    bus->last_event_status = event_status;
    bus->last_event_reason = event_reason;
    /* A failed manual attempt must not keep blocking the automatic
     * scan/connect recovery path with a stale guard deadline. */
    bus->manual_connect_until_ms = 0;
    bus->state_since_ms = kernel_tic_ms(0);
    snprintf(bus->last_reason, sizeof(bus->last_reason), "%s",
            reason ? reason : "disconnected");
    brcmf_reset_runtime_state(true);
    /* may run in event context: defer the mpc dcmd to the worker */
    bus->mpc_restore_pending = true;
    if (was_connected || reason != NULL) {
        brcm_log("link reset: reason=%s event=%u status=%u fw_reason=%u recoveries=%u\n",
                reason ? reason : "unknown",
                event_type,
                event_status,
                event_reason,
                bus->recovery_count);
    }
}

static bool brcmf_worker_has_work(void)
{
    if (!bus) {
        return false;
    }
    if (bus->ctrl_frame_stat || bus->rxpending) {
        return true;
    }
    if (bus->tx_queue && !bus->fcstate &&
            queue_buffer_check(bus->tx_queue) > 0) {
        return true;
    }
    return false;
}

/*
 * Work that can be drained back-to-back without waiting. Unlike
 * brcmf_worker_has_work(), this excludes states that cannot make
 * immediate progress (rxskip stall, hardware flow control) and the
 * scan/connect states, so the worker only spins when real RX/TX
 * data is genuinely ready to move.
 */
static bool brcmf_worker_has_pending_io(void)
{
    uint8_t tx_credit;

    if (!bus) {
        return false;
    }
    /* RX draining is independent of flow control; only skip while
     * rxskip is blocking progress (recovered via 200ms watchdog). */
    if (bus->rxpending && !bus->rxskip &&
            !brcmf_rx_queue_should_pause()) {
        return true;
    }
    /* TX/ctrl only make progress when the firmware currently offers TX
     * window credits. Without this, a queued DHCP/control frame behind an
     * exhausted window keeps the worker on the sleep_us=0 fast path and
     * burns CPU even though DPC cannot move a single byte yet. */
    if (!bus->fcstate) {
        tx_credit = (uint8_t)(bus->tx_max - bus->tx_seq);
        if (tx_credit == 0 || (tx_credit & 0x80) != 0) {
            return false;
        }
        if (bus->ctrl_frame_stat) {
            return true;
        }
        if (bus->tx_queue && queue_buffer_check(bus->tx_queue) > 0) {
            return true;
        }
    }

    return false;
}

static bool brcmf_worker_irq_pending(void)
{
    uint8_t devpend;

    if (!bus)
        return false;

    /*
     * Expensive fallback, not the first question asked: this is a func0 CMD52,
     * so it pays SDHCI_MIN_CMD_GAP_US (250us) of issue-side spacing on top of
     * the transfer. The worker only reaches it when the free MMIO latch in
     * sdhci_card_irq_pending() said "quiet", which keeps that cost off the hot
     * path while still catching a card that does not drive DAT1.
     */
    brcmf_stat.func0_probes++;

    devpend = brcmf_sdiod_func0_rb(SDIO_CCCR_INTx, NULL);
    return (devpend & (INTR_STATUS_FUNC1 | INTR_STATUS_FUNC2)) != 0;
}

static uint32_t brcmf_worker_idle_cap_usec(void)
{
    if (!bus)
        return BRCMF_WORKER_BUSY_SLEEP_US;

    if (bus->state == CONNECTED)
        return BRCMF_WORKER_CONNECTED_IDLE_MAX_US;

    return BRCMF_WORKER_DISCONNECTED_IDLE_MAX_US;
}

static bool brcmf_ctl_poll_should_run_dpc(uint32_t attempt)
{
    if (attempt < BRCMF_CTL_FAST_POLL_LOOPS)
        return true;

    if (brcmf_worker_irq_pending())
        return true;

    if (!brcmf_worker_has_work())
        return false;

    if (attempt < BRCMF_CTL_MEDIUM_POLL_LOOPS)
        return (attempt & 1U) == 0;

    return (attempt & 3U) == 0;
}

static uint32_t brcmf_ctl_poll_sleep_usec(uint32_t attempt)
{
    if (attempt < BRCMF_CTL_FAST_POLL_LOOPS)
        return BRCMF_CTL_FAST_SLEEP_US;

    if (attempt < BRCMF_CTL_MEDIUM_POLL_LOOPS)
        return BRCMF_CTL_MEDIUM_SLEEP_US;

    return BRCMF_CTL_SLOW_SLEEP_US;
}

static void brcmf_scan_set_mpc(bool enable)
{
    int err;
    bool want_off;

    if (!bus)
        return;

    want_off = !enable;
    if (bus->scan_mpc_off == want_off)
        return;

    err = brcmf_fil_iovar_int_set(0, "mpc", enable ? 1 : 0);
    if (err) {
        brcm_log("set mpc %d failed (%d)\n", enable ? 1 : 0, err);
        return;
    }

    bus->scan_mpc_off = want_off;
}

static inline void brcm_wakeup_dev(int evt)
{
    if (dev == NULL || dev->mnt_info.node <= 0)
        return;
    if ((evt & VFS_EVT_RD) != 0)
        brcmf_stat.rd_wakeups++;
    vfs_wakeup(dev->mnt_info.node, evt);
}

static void brcmf_set_init_failed(int err)
{
    if (!bus)
        return;

    if (err == 0)
        err = -1;
    bus->init_error = err;
    bus->init_failed = true;
    bus->last_error = err;
    bus->last_event_type = 0;
    bus->last_event_status = 0;
    bus->last_event_reason = 0;
    snprintf(bus->last_reason, sizeof(bus->last_reason), "%s", "init failed");
    brcm_wakeup_dev(VFS_EVT_RD | VFS_EVT_WR);
}

static volatile int brcm_init_phase;      /* 0=running, 1=probe, 2=preinit */
static volatile uint32_t brcm_init_phase_ms;
static volatile bool brcm_worker_exited;
static pthread_t brcm_worker_tid;

static void brcm_init_phase_mark(int phase)
{
    brcm_init_phase_ms = kernel_tic_ms(0);
    brcm_init_phase = phase;
}

static void brcmf_wlan_reg_on(bool on)
{
    /* WL_REG_ON is gio GPIO28 on Pi5 (brcmstb-gpio); the same line
     * main.c pulses for the first boot. */
    pi5_platform_reg_on(on);
}

/*
 * Full WLAN platform reset: power-cycle the module and re-enumerate the
 * SDIO card. Used between firmware re-download attempts when the chip
 * came up wedged (firmware never leaves reset / dead command path).
 */
static void brcm_platform_reset(void)
{
    /* Retire the card IRQ before the reset: mmc_hw_reset() -> sdhci_init()
     * would otherwise clear SIGNAL_ENABLE / INT_ENABLE out from under a
     * live handler. sdhci_init() also calls sdhci_card_irq_off() itself as
     * a belt-and-braces guard, but doing it here keeps the retire close to
     * the WL_REG_ON drop that logically ends the previous session. */
    sdhci_card_irq_off("platform_reset");
    brcmf_wlan_reg_on(false);
    usleep(20000);
    brcmf_wlan_reg_on(true);
    usleep(300000);
    (void)mmc_hw_reset();
}

/*
 * Release everything brcmf_sdiod_probe() allocated. The bus pointer is
 * cleared first so IPC handlers that hit the driver across the restart
 * gap see NULL and fail gracefully instead of touching freed memory.
 */
static void brcmf_probe_cleanup(void)
{
    struct brcmf_dev *b = bus;

    bus = NULL;
    if (!b)
        return;
    free(b->rxhdr);
    free(b->rxctl);
    if (b->rx_queue)
        queue_buffer_free(b->rx_queue);
    if (b->tx_queue)
        queue_buffer_free(b->tx_queue);
    free(b);
}

static void brcmf_teardown_for_restart(void)
{
    brcmf_set_init_failed(-EBUSY);
    brcmf_probe_cleanup();
}

static inline uint8_t brcmf_sdio_getdatoffset(uint8_t *swheader)
{
    uint32_t hdrvalue;
    hdrvalue = *(uint32_t *)swheader;
    return (uint8_t)((hdrvalue & SDPCM_DOFFSET_MASK) >> SDPCM_DOFFSET_SHIFT);
}


static int brcmf_sdiod_set_backplane_window(uint32_t addr)
{
    uint32_t v, bar0 = addr & SBSDIO_SBWINDOW_MASK;
    int err = 0, i, retry;

    if (bar0 == bus->sbwad)
        return 0;

    for (retry = 0; retry < 3; retry++) {
        int verify_err = 0;

        err = 0;
        v = bar0 >> 8;
        for (i = 0 ; i < 3 && !err ; i++, v >>= 8)
            brcmf_sdiod_writeb(SBSDIO_FUNC1_SBADDRLOW + i,
                       v & 0xff, &err);

        if (!err) {
            v = bar0 >> 8;
            for (i = 0; i < 3; i++, v >>= 8) {
                uint8_t reg;
                uint8_t want = v & 0xff;

                reg = brcmf_sdiod_readb(SBSDIO_FUNC1_SBADDRLOW + i,
                            &verify_err);
                if (verify_err || reg != want) {
                    err = verify_err ? verify_err : -EIO;
                    break;
                }
            }
        }

        if (!err) {
            bus->sbwad = bar0;
            return 0;
        }

        usleep(1000);
    }

    if (err) {
        int ferr = 0;
        uint8_t ioe = brcmf_sdiod_func0_rb(SDIO_CCCR_IOEx, &ferr);
        uint8_t ior = brcmf_sdiod_func0_rb(SDIO_CCCR_IORx, &ferr);
        uint8_t clk = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR, NULL);
        uint8_t sleep = brcmf_sdiod_readb(SBSDIO_FUNC1_SLEEPCSR, NULL);
        uint8_t wake = brcmf_sdiod_readb(SBSDIO_FUNC1_WAKEUPCTRL, NULL);

        brcm_log("sbwindow write failed addr=0x%08x bar0=0x%08x step=%d err=%d ioe=0x%02x ior=0x%02x clk=0x%02x sleep=0x%02x wake=0x%02x\n",
              addr, bar0, i, err, ioe, ior, clk, sleep, wake);
    }
    return err;
}

static int brcmf_sdiod_skbuff_read(
                   int func, uint32_t addr,
                   struct sk_buff *skb)
{
    unsigned int req_sz;
    int err;

    /* Single skb use the standard mmc interface */
    req_sz = skb->len + 3;
    req_sz &= (uint)~3;

    switch (func) {
    case 1:
        err = sdio_memcpy_fromio(func, ((uint8_t *)(skb->data)), addr,
                     req_sz);
        break;
    case 2:
        err = sdio_readsb(func, ((uint8_t *)(skb->data)), addr, req_sz);
        break;
    default:
        /* bail out as things are really fishy here */
        brcm_log("invalid sdio function number: %d\n", func);
        err = -ENOMEDIUM;
    }

    return err;
}

static int brcmf_sdiod_skbuff_write(
                    int func, uint32_t addr,
                    struct sk_buff *skb)
{
    unsigned int req_sz;
    int err;
    static uint8_t f2_block_buf[512];
    /* bounce buffer for multi-block writes: worst case is a
     * MAX_FRAME_SIZE payload + SDPCM headers rounded up to blocksize */
    static uint8_t f2_multi_buf[MAX_FRAME_SIZE + 1024];

    /* Single skb use the standard mmc interface */
    req_sz = skb->len + 3;
    req_sz &= (uint)~3;

    if (func == 2) {
        /* F2 data writes must always use fixed address (FIFO mode) */
        if (bus->blocksize && req_sz > 64 &&
            req_sz <= (unsigned int)bus->blocksize) {
            memset(f2_block_buf, 0, bus->blocksize);
            memcpy(f2_block_buf, skb->data, req_sz);
            err = sdio_writesb_block(func, addr, f2_block_buf, 1, bus->blocksize);
        } else if (bus->blocksize && req_sz > (unsigned int)bus->blocksize &&
                   ((req_sz + bus->blocksize - 1) / bus->blocksize) *
                       (unsigned int)bus->blocksize <= sizeof(f2_multi_buf)) {
            /* Pad to a whole number of blocks so the frame goes out as a
             * single block-mode CMD53 instead of block + byte-mode pair;
             * the dongle takes the real length from the SDPCM hw header,
             * tail padding is ignored (same contract as the ctrl path). */
            unsigned int nblocks = (req_sz + bus->blocksize - 1) / bus->blocksize;
            unsigned int padded = nblocks * bus->blocksize;
            memcpy(f2_multi_buf, skb->data, req_sz);
            memset(f2_multi_buf + req_sz, 0, padded - req_sz);
            err = sdio_writesb_block(func, addr, f2_multi_buf, nblocks, bus->blocksize);
        } else {
            err = sdio_writesb(func, addr, ((uint8_t *)(skb->data)), req_sz);
        }
    } else {
        err = sdio_memcpy_toio(func, addr, ((uint8_t *)(skb->data)), req_sz);
    }

    if (err < 0) {
        brcm_log("sdio write failed func=%d addr=0x%x len=%u req=%u err=%d state=%d clk=%d tx_seq=%u tx_max=%u flow=0x%02x\n",
              func, addr, skb->len, req_sz, err,
              bus ? (int)bus->state : -1,
              bus ? bus->clkstate : -1,
              bus ? bus->tx_seq : 0,
              bus ? bus->tx_max : 0,
              bus ? bus->flowcontrol : 0);
    }
    return err;
}

int
brcmf_sdiod_ramrw(bool write, uint32_t address,
          uint8_t *data, uint size)
{
    int err = 0;
    uint32_t sdaddr;
    uint dsize;
    uint req_sz;
    static uint8_t ramrw_buf[BRCMF_RAMRW_SCRATCH];

    /* Do the transfer(s) */
    while (size) {
        /* Recompute offset/size per chunk; 4K chunking can span multiple
         * transfers within one 32K backplane window.
         */
        sdaddr = address & SBSDIO_SB_OFT_ADDR_MASK;
        dsize = min_t(uint, BRCMF_RAMRW_CHUNK, size);
        dsize = min_t(uint, dsize, SBSDIO_SB_OFT_ADDR_LIMIT - sdaddr);

        /* Set the backplane window to include the start address */
        err = brcmf_sdiod_set_backplane_window(address);
        if (err)
            break;

        // brcm_log("%s %d bytes at offset 0x%08x in window 0x%08x\n",
        //       write ? "write" : "read", dsize,
        //       sdaddr, address & SBSDIO_SBWINDOW_MASK);

        sdaddr &= SBSDIO_SB_OFT_ADDR_MASK;
        sdaddr |= SBSDIO_SB_ACCESS_2_4B_FLAG;
        req_sz = (dsize + 3) & (uint)~3;

        if (write) {
            memset(ramrw_buf, 0, req_sz);
            memcpy(ramrw_buf, data, dsize);
            err = sdio_memcpy_toio(1, sdaddr, ramrw_buf, req_sz);
        } else {
            err = sdio_memcpy_fromio(1, ramrw_buf, sdaddr, req_sz);
        }

        if (err) {
            brcm_log("membytes transfer failed\n");
            break;
        }
        if (!write)
            memcpy(data, ramrw_buf, dsize);

        /* Adjust for next transfer (if any) */
        size -= dsize;
        if (size) {
            data += dsize;
            address += dsize;
        }
    }

    return err;
}

uint32_t brcmf_sdiod_readl(uint32_t addr, int *ret)
{
    uint32_t data = 0;
    int retval;

    retval = brcmf_sdiod_set_backplane_window(addr);
    if (retval)
        goto out;

    addr &= SBSDIO_SB_OFT_ADDR_MASK;
    addr |= SBSDIO_SB_ACCESS_2_4B_FLAG;
    data = sdio_readl(1, addr, &retval);



out:
    if (ret)
        *ret = retval;

    return data;
}

void brcmf_sdiod_writel(uint32_t addr,
            uint32_t data, int *ret)
{
    int retval;

    retval = brcmf_sdiod_set_backplane_window(addr);
    if (retval)
        goto out;

    addr &= SBSDIO_SB_OFT_ADDR_MASK;
    addr |= SBSDIO_SB_ACCESS_2_4B_FLAG;
    sdio_writel(1, data, addr, &retval);

out:
    if (ret)
        *ret = retval;
}

void brcm_dummy_read(uint32_t addr, int len){
    int ret;
    for(int i= 0; i < len; i++){
        sdio_readb(0, addr + i, &ret);
        if (ret) {
            brcm_log("Failed %d\n", ret);
        }
    }
}
/*****************************************************************/

static int brcmf_sdio_buscoreprep(void)
{
    int err = 0;
    uint8_t clkval, clkset;

    /* Try forcing SDIO core to do ALPAvail request only */
    clkset = SBSDIO_FORCE_HW_CLKREQ_OFF | SBSDIO_ALP_AVAIL_REQ;
    brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR, clkset, &err);
    if (err) {
        brcm_log("error writing for HT off\n");
        return err;
    }

    /* If register supported, wait for ALPAvail and then force ALP */
    /* This may take up to 15 milliseconds */
    clkval = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR, NULL);

    if ((clkval & ~SBSDIO_AVBITS) != clkset) {
        brcm_log("ChipClkCSR access: wrote 0x%02x read 0x%02x\n",
              clkset, clkval);
        return -EACCES;
    }

    /* ALP typically comes up within ~15ms, but right after WL_REG_ON
     * release the XTAL can need several tens of ms. Bound the poll on
     * the wall clock (not a 15000-iteration tight loop, which burned
     * CPU for seconds when every CMD52 read came back erroring), but
     * keep the budget wide enough that a cold chip still makes it. */
    {
        uint64_t alp_start = get_timer(0);
        while (!SBSDIO_ALPAV(clkval)) {
            /* elapsed-since-start: get_timer() deltas are unsigned, a
             * "now + budget" deadline underflows and breaks instantly */
            if (get_timer(alp_start) >= 200)
                break;
            usleep(100);
            clkval = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR, NULL);
        }
    }
    
    if (!SBSDIO_ALPAV(clkval)) {
        brcm_log("timeout on ALPAV wait, clkval 0x%02x\n",
              clkval);
        return -EBUSY;
    }

    clkset = SBSDIO_FORCE_HW_CLKREQ_OFF | SBSDIO_FORCE_ALP;
    brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR, clkset, &err);
    usleep(65);

    /* Also, disable the extra SDIO pull-ups */
    brcmf_sdiod_writeb(SBSDIO_FUNC1_SDIOPULLUP, 0, NULL);

    return 0;
}

/* SDIO Pad drive strength to select value mappings */
struct sdiod_drive_str {
    uint8_t strength;    /* Pad Drive Strength in mA */
    uint8_t sel;     /* Chip-specific select value */
};

/* SDIO Drive Strength to sel value table for PMU Rev 11 (1.8V) */
static const struct sdiod_drive_str sdiod_drvstr_tab1_1v8[] = {
    {32, 0x6},
    {26, 0x7},
    {22, 0x4},
    {16, 0x5},
    {12, 0x2},
    {8, 0x3},
    {4, 0x0},
    {0, 0x1}
};

/* SDIO Drive Strength to sel value table for PMU Rev 13 (1.8v) */
static const struct sdiod_drive_str sdiod_drive_strength_tab5_1v8[] = {
    {6, 0x7},
    {5, 0x6},
    {4, 0x5},
    {3, 0x4},
    {2, 0x2},
    {1, 0x1},
    {0, 0x0}
};

/* SDIO Drive Strength to sel value table for PMU Rev 17 (1.8v) */
static const struct sdiod_drive_str sdiod_drvstr_tab6_1v8[] = {
    {3, 0x3},
    {2, 0x2},
    {1, 0x1},
    {0, 0x0} };

/* SDIO Drive Strength to sel value table for 43143 PMU Rev 17 (3.3V) */
static const struct sdiod_drive_str sdiod_drvstr_tab2_3v3[] = {
    {16, 0x7},
    {12, 0x5},
    {8,  0x3},
    {4,  0x1}
};


static void
brcmf_sdio_drivestrengthinit(uint32_t drivestrength)
{
    const struct sdiod_drive_str *str_tab = NULL;
    uint32_t str_mask;
    uint32_t str_shift;
    uint32_t i;
    uint32_t drivestrength_sel = 0;
    uint32_t cc_data_temp;
    uint32_t addr;

    if (!(bus->ci->cc_caps & CC_CAP_PMU))
        return;

    switch (SDIOD_DRVSTR_KEY(bus->ci->chip, bus->ci->pmurev)) {
    case SDIOD_DRVSTR_KEY(BRCM_CC_4330_CHIP_ID, 12):
        str_tab = sdiod_drvstr_tab1_1v8;
        str_mask = 0x00003800;
        str_shift = 11;
        break;
    case SDIOD_DRVSTR_KEY(BRCM_CC_4334_CHIP_ID, 17):
        str_tab = sdiod_drvstr_tab6_1v8;
        str_mask = 0x00001800;
        str_shift = 11;
        break;
    case SDIOD_DRVSTR_KEY(BRCM_CC_43143_CHIP_ID, 17):
        /* note: 43143 does not support tristate */
        i = ARRAY_SIZE(sdiod_drvstr_tab2_3v3) - 1;
        if (drivestrength >= sdiod_drvstr_tab2_3v3[i].strength) {
            str_tab = sdiod_drvstr_tab2_3v3;
            str_mask = 0x00000007;
            str_shift = 0;
        } else
            brcm_log("Invalid SDIO Drive strength for chip %s, strength=%d\n",
                  bus->ci->name, drivestrength);
        break;
    case SDIOD_DRVSTR_KEY(BRCM_CC_43362_CHIP_ID, 13):
        str_tab = sdiod_drive_strength_tab5_1v8;
        str_mask = 0x00003800;
        str_shift = 11;
        break;
    default:
        break;
    }

    if (str_tab != NULL) {
        struct brcmf_core *pmu = brcmf_chip_get_pmu();

        for (i = 0; str_tab[i].strength != 0; i++) {
            if (drivestrength >= str_tab[i].strength) {
                drivestrength_sel = str_tab[i].sel;
                break;
            }
        }
        addr = CORE_CC_REG(pmu->base, chipcontrol_addr);
        brcmf_sdiod_writel(addr, 1, NULL);
        cc_data_temp = brcmf_sdiod_readl(addr, NULL);
        cc_data_temp &= ~str_mask;
        drivestrength_sel <<= str_shift;
        cc_data_temp |= drivestrength_sel;
        brcmf_sdiod_writel(addr, cc_data_temp, NULL);

    }
}

/* enable KSO bit */
static int brcmf_sdio_kso_init()
{
    struct brcmf_core *core = bus->sdio_core;
    uint8_t val;
    int err = 0;

    /* KSO bit added in SDIO core rev 12 */
    if (core->rev < 12)
        return 0;

    val = brcmf_sdiod_readb(SBSDIO_FUNC1_SLEEPCSR, &err);
    if (err) {
        brcm_log("error reading SBSDIO_FUNC1_SLEEPCSR\n");
        return err;
    }

    if (!(val & SBSDIO_FUNC1_SLEEPCSR_KSO_MASK)) {
        val |= (SBSDIO_FUNC1_SLEEPCSR_KSO_EN <<
            SBSDIO_FUNC1_SLEEPCSR_KSO_SHIFT);
        brcmf_sdiod_writeb(SBSDIO_FUNC1_SLEEPCSR,
                   val, &err);
        if (err) {
            brcm_log("error writing SBSDIO_FUNC1_SLEEPCSR\n");
            return err;
        }
    }

    return 0;
}

/* clkstate */
#define CLK_NONE    0
#define CLK_SDONLY  1
#define CLK_PENDING 2
#define CLK_AVAIL   3

#define HOSTINTMASK     (I_HMB_SW_MASK | I_CHIPACTIVE)

/* Change idle/active SD state */
static int brcmf_sdio_sdclk(bool on)
{

    if (on)
        bus->clkstate = CLK_SDONLY;
    else
        bus->clkstate = CLK_NONE;

    return 0;
}

static int brcmf_sdio_wait_fw_ready(struct sdpcm_shared *sh);
static bool brcmf_chip_sr_capable();


/* Turn backplane clock on or off */
static int brcmf_sdio_htclk(bool on, bool pendok)
{
    int err;
    uint8_t clkctl, clkreq, devctl;
    unsigned long timeout;

    clkctl = 0;

    if (on) {
        /* Request HT Avail */
        clkreq = (bus->alp_only) ? SBSDIO_ALP_AVAIL_REQ : SBSDIO_HT_AVAIL_REQ;

        brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR,
                   clkreq, &err);
        if (err) {
            brcm_log("HT Avail request error: %d\n", err);
            return -EBADE;
        }

        /* Check current status */
        clkctl = brcmf_sdiod_readb(
                       SBSDIO_FUNC1_CHIPCLKCSR, &err);
        if (err) {
            brcm_log("HT Avail read error: %d\n", err);
            return -EBADE;
        }

        /* Go to pending and await interrupt if appropriate */
        if (!SBSDIO_CLKAV(clkctl, bus->alp_only) && pendok) {
            /* Allow only clock-available interrupt */
            devctl = brcmf_sdiod_readb(
                           SBSDIO_DEVICE_CTL, &err);
            if (err) {
                brcm_log("Devctl error setting CA: %d\n", err);
                return -EBADE;
            }

            devctl |= SBSDIO_DEVCTL_CA_INT_ONLY;
            brcmf_sdiod_writeb(SBSDIO_DEVICE_CTL,
                       devctl, &err);
            bus->clkstate = CLK_PENDING;

            return 0;
        } else if (bus->clkstate == CLK_PENDING) {
            /* Cancel CA-only interrupt filter */
            devctl = brcmf_sdiod_readb(
                           SBSDIO_DEVICE_CTL, &err);
            devctl &= ~SBSDIO_DEVCTL_CA_INT_ONLY;
            brcmf_sdiod_writeb( SBSDIO_DEVICE_CTL,
                       devctl, &err);
        }

        /* Otherwise, wait here (polling) for HT Avail */
        timeout = 15;
        while (!SBSDIO_CLKAV(clkctl, bus->alp_only)) {
            clkctl = brcmf_sdiod_readb(
                           SBSDIO_FUNC1_CHIPCLKCSR,
                           &err);
            if (timeout-- == 0)
                break;
            else
                usleep(100000);
        }

        if (err) {
            brcm_log("HT Avail request error: %d\n", err);
            return -EBADE;
        }
        if (!SBSDIO_CLKAV(clkctl, bus->alp_only)) {
            brcm_log("HT Avail timeout (%d): clkctl 0x%02x\n",
                  PMU_MAX_TRANSITION_DLY, clkctl);
            return -EBADE;
        }

        /* Mark clock available */
        bus->clkstate = CLK_AVAIL;

        if (!bus->alp_only) {
            if (SBSDIO_ALPONLY(clkctl))
                brcm_log("HT Clock should be on\n");
        }

    } else {
        clkreq = 0;

        if (bus->clkstate == CLK_PENDING) {
            /* Cancel CA-only interrupt filter */
            devctl = brcmf_sdiod_readb(
                           SBSDIO_DEVICE_CTL, &err);
            devctl &= ~SBSDIO_DEVCTL_CA_INT_ONLY;
            brcmf_sdiod_writeb(SBSDIO_DEVICE_CTL,
                       devctl, &err);
        }

        bus->clkstate = CLK_SDONLY;
        brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR,
                   clkreq, &err);
        if (err) {
            brcm_log("Failed access turning clock off: %d\n",
                  err);
            return -EBADE;
        }
    }
    return 0;
}


/* Transition SD and backplane clock readiness */
static int brcmf_sdio_clkctl(int target, bool pendok)
{
    /* Early exit if we're already there */
    if (bus->clkstate == target)
        return 0;

    switch (target) {
    case CLK_AVAIL:
        /* Make sure SD clock is available */
        if (bus->clkstate == CLK_NONE)
            brcmf_sdio_sdclk(true);
        /* Now request HT Avail on the backplane */
        brcmf_sdio_htclk(true, pendok);
        break;

    case CLK_SDONLY:
        /* Remove HT request, or bring up SD clock */
        if (bus->clkstate == CLK_NONE)
            brcmf_sdio_sdclk(true);
        else if (bus->clkstate == CLK_AVAIL)
            brcmf_sdio_htclk(false, false);
        else
            brcm_log("request for %d -> %d\n",
                  bus->clkstate, target);
        break;

    case CLK_NONE:
        /* Make sure to remove HT request */
        if (bus->clkstate == CLK_AVAIL)
            brcmf_sdio_htclk(false, false);
        /* Now remove the SD clock */
        brcmf_sdio_sdclk(false);
        break;
    }
    return 0;
}


static bool
brcmf_sdio_verifymemory(uint32_t ram_addr,
            const uint8_t *ram_data, uint ram_sz)
{
    uint8_t *ram_cmp;
    int err;
    bool ret = false;
    int address;
    unsigned int offset;
    unsigned int len;

    ram_cmp = (uint8_t *)malloc(2048);
    /* do not proceed while no memory but  */
    if (!ram_cmp)
        return true;

    address = ram_addr;
    offset = 0;
    while (offset < ram_sz) {
        len = ((offset + 2048) < ram_sz) ? 2048 :
              ram_sz - offset;
        err = brcmf_sdiod_ramrw(false, address, ram_cmp, len);
        if (err) {
            brcm_log("error %d on reading %d membytes at 0x%08x\n",
                  err, len, address);
            ret = false;
            break;
        } else if (memcmp(ram_cmp, &ram_data[offset], len)) {
            brcm_log("Downloaded RAM image is corrupted, block offset is %d, len is %d\n",
                  offset, len);
            ret = false;
            break;
        }
        offset += len;
        address += len;
    }
    if(offset == ram_sz){
        ret = true;
    }
    free(ram_cmp);

    return ret;
}

static int brcmf_sdio_download_code_file(const uint8_t *fw, int len)
{
    int err;

    err = brcmf_sdiod_ramrw(true, bus->ci->rambase,
                (uint8_t *)fw, len);
    if (err)
        brcm_log("error %d on writing %d membytes at 0x%08x\n",
              err, len, bus->ci->rambase);
    else if (!brcmf_sdio_verifymemory(bus->ci->rambase, fw, len))
        err = -EIO;

    return err;
}

static int brcmf_sdio_download_nvram(const uint8_t  *vars, int varsz)
{
    int address;
    int err;

    address = bus->ci->ramsize - varsz + bus->ci->rambase;
    err = brcmf_sdiod_ramrw(true, address, (uint8_t*)vars, varsz);
    if (err)
        brcm_log("error %d on writing %d nvram bytes at 0x%08x\n",
              err, varsz, address);
    else if (!brcmf_sdio_verifymemory(address, vars, varsz))
        err = -EIO;

    return err;
}

static int brcmf_sdio_download_firmware(uint8_t *fw, uint32_t len,  uint8_t *nvram, uint32_t nvlen)
{
    int bcmerror;
    uint32_t rstvec = *((uint32_t*)fw);
    uint32_t nvram_addr;

    brcmf_sdio_clkctl(CLK_AVAIL, false);
    nvram_addr = bus->ci->ramsize - nvlen + bus->ci->rambase;
    if ((bus->ci->rambase + len) > nvram_addr) {
        brcm_log("firmware layout overlap: fw_end=0x%08x nvram_addr=0x%08x\n",
              bus->ci->rambase + len, nvram_addr);
        return -EOVERFLOW;
    }

    bcmerror = brcmf_sdio_download_code_file(fw, len);
    if (bcmerror) {
        brcm_log("dongle image file download failed\n");
        goto err;
    }

    bcmerror = brcmf_sdio_download_nvram(nvram, nvlen);
    if (bcmerror) {
        brcm_log("dongle nvram file download failed\n");
        goto err;
    }

    /* Take arm out of reset */
    if (!brcmf_chip_set_active(rstvec)) {
        brcm_log("error getting out of ARM core reset\n");
        bcmerror = -EIO;
        goto err;
    }

err:
    brcmf_sdio_clkctl(CLK_SDONLY, false);
    return bcmerror;
}

/*
 * Software allocation of To SB Mailbox resources
 */

/* tosbmailbox bits corresponding to intstatus bits */
#define SMB_NAK     (1 << 0)    /* Frame NAK */
#define SMB_INT_ACK (1 << 1)    /* Host Interrupt ACK */
#define SMB_USE_OOB (1 << 2)    /* Use OOB Wakeup */
#define SMB_DEV_INT (1 << 3)    /* Miscellaneous Interrupt */

/* tosbmailboxdata */
#define SMB_DATA_VERSION_SHIFT  16  /* host protocol version */

/*
 * Software allocation of To Host Mailbox resources
 */

/* intstatus bits */
#define I_HMB_FC_STATE  I_HMB_SW0   /* Flow Control State */
#define I_HMB_FC_CHANGE I_HMB_SW1   /* Flow Control State Changed */
#define I_HMB_FRAME_IND I_HMB_SW2   /* Frame Indication */
#define I_HMB_HOST_INT  I_HMB_SW3   /* Miscellaneous Interrupt */

/* tohostmailboxdata */
#define HMB_DATA_NAKHANDLED 0x0001  /* retransmit NAK'd frame */
#define HMB_DATA_DEVREADY   0x0002  /* talk to host after enable */
#define HMB_DATA_FC     0x0004  /* per prio flowcontrol update flag */
#define HMB_DATA_FWREADY    0x0008  /* fw ready for protocol activity */
#define HMB_DATA_FWHALT     0x0010  /* firmware halted */

#define HMB_DATA_FCDATA_MASK    0xff000000
#define HMB_DATA_FCDATA_SHIFT   24

#define HMB_DATA_VERSION_MASK   0x00ff0000
#define HMB_DATA_VERSION_SHIFT  16

static inline bool brcmf_sdio_valid_shared_address(uint32_t addr)
{
    return !(addr == 0 || ((~addr >> 16) & 0xffff) == (addr & 0xffff));
}

static bool brcmf_chip_sr_capable(){
    uint32_t pmu_cc3_mask = BIT(2);
    struct brcmf_core *pmu =  brcmf_chip_get_pmu();
    uint32_t addr = CORE_CC_REG(pmu->base, chipcontrol_addr);
    brcmf_sdiod_writel(addr, 3, NULL);
    addr = CORE_CC_REG(pmu->base, chipcontrol_data);
    uint32_t reg = brcmf_sdiod_readl(addr, NULL);
    return (reg & pmu_cc3_mask) != 0;
}

static bool brcmf_sdio_shared_addr_ready(uint32_t *addr)
{
    uint32_t shaddr;
    uint32_t addr_le = 0;
    int rv;

    if (!bus || !bus->ci || !addr)
        return false;

    shaddr = bus->ci->rambase + bus->ci->ramsize - 4;
    if (!bus->ci->rambase && brcmf_chip_sr_capable())
        shaddr -= bus->ci->srsize;

    rv = brcmf_sdiod_ramrw(false, shaddr, (uint8_t *)&addr_le, 4);
    if (rv < 0)
        return false;

    *addr = le32_to_cpu(addr_le);
    return brcmf_sdio_valid_shared_address(*addr);
}

static int brcmf_sdio_readshared(struct sdpcm_shared *sh)
{
    uint32_t addr = 0;
    int rv;
    uint32_t shaddr = 0;
    struct sdpcm_shared_le sh_le;
    uint32_t addr_le;

    /*
     * Read last word in socram to determine
     * address of sdpcm_shared structure
     */
    shaddr = bus->ci->rambase + bus->ci->ramsize - 4;
    if (!bus->ci->rambase && brcmf_chip_sr_capable(bus->ci))
        shaddr -= bus->ci->srsize;
    rv = brcmf_sdiod_ramrw(false, shaddr, (uint8_t *)&addr_le, 4);
    if (rv < 0)
        goto fail;

    /*
     * Check if addr is valid.
     * NVRAM length at the end of memory should have been overwritten.
     */
    addr = le32_to_cpu(addr_le);
    if (!brcmf_sdio_valid_shared_address(addr)) {
        brcm_log("invalid sdpcm_shared address 0x%08X\n", addr);
        rv = -EINVAL;
        goto fail;
    }

    /* Read hndrte_shared structure */
    rv = brcmf_sdiod_ramrw(false, addr, (uint8_t *)&sh_le, sizeof(struct sdpcm_shared_le));
    if (rv < 0)
        goto fail;

    /* Endianness */
    sh->flags = le32_to_cpu(sh_le.flags);
    sh->trap_addr = le32_to_cpu(sh_le.trap_addr);
    sh->assert_exp_addr = le32_to_cpu(sh_le.assert_exp_addr);
    sh->assert_file_addr = le32_to_cpu(sh_le.assert_file_addr);
    sh->assert_line = le32_to_cpu(sh_le.assert_line);
    sh->console_addr = le32_to_cpu(sh_le.console_addr);
    sh->msgtrace_addr = le32_to_cpu(sh_le.msgtrace_addr);

    if ((sh->flags & SDPCM_SHARED_VERSION_MASK) > SDPCM_SHARED_VERSION) {
        brcm_log("sdpcm shared version unsupported: dhd %d dongle %d\n",
              SDPCM_SHARED_VERSION,
              sh->flags & SDPCM_SHARED_VERSION_MASK);
        return -EPROTO;
    }
    return 0;

fail:
    brcm_log("unable to obtain sdpcm_shared info: rv=%d (addr=0x%x)\n",
          rv, addr);
    return rv;
}

static int brcmf_sdio_checkdied(void)
{
    int error;
    struct sdpcm_shared sh;

    error = brcmf_sdio_readshared(&sh);

    if (error < 0)
        return error;

    if ((sh.flags & SDPCM_SHARED_ASSERT_BUILT) == 0)
        brcm_log("firmware not built with -assert\n");
    else if (sh.flags & SDPCM_SHARED_ASSERT)
        brcm_log("assertion in dongle\n");

    if (sh.flags & SDPCM_SHARED_TRAP) {
        brcm_log("firmware trap in dongle\n");
        //brcmf_sdio_trap_info(NULL, bus, &sh);
    }

    return 0;
}

static int brcmf_sdio_wait_fw_ready(struct sdpcm_shared *sh)
{
    struct brcmf_core *core = bus->sdio_core;
    uint32_t shaddr;
    uint32_t addr_le = 0;
    uint32_t addr = 0;
    uint32_t hmb_data = 0;
    int attempt;
    int err = 0;

    shaddr = bus->ci->rambase + bus->ci->ramsize - 4;
    if (!bus->ci->rambase && brcmf_chip_sr_capable())
        shaddr -= bus->ci->srsize;

    memset(sh, 0, sizeof(*sh));

    for (attempt = 0; attempt < 40; attempt++) {
        hmb_data = brcmf_sdiod_readl(core->base + SD_REG(tohostmailboxdata), &err);
        if (!err && (hmb_data & (HMB_DATA_DEVREADY | HMB_DATA_FWREADY))) {
            brcmf_sdiod_writel(core->base + SD_REG(tosbmailbox), SMB_INT_ACK, &err);
        }

        err = brcmf_sdiod_ramrw(false, shaddr, (uint8_t *)&addr_le, 4);
        if (!err) {
            addr = le32_to_cpu(addr_le);
            if (brcmf_sdio_valid_shared_address(addr)) {
                err = brcmf_sdio_readshared(sh);
                if (!err)
                    return 0;
            }
        }

        usleep(50000);
    }

    brcm_log("firmware ready timeout: hmb=0x%08x shared=0x%08x err=%d\n",
          hmb_data, addr, err);
    return err ? err : -ETIMEDOUT;
}

int brcmf_sdiod_recv_pkt(struct sk_buff *pkt)
{
    uint32_t addr = bus->cc_core->base;
    int err = 0;

    err = brcmf_sdiod_set_backplane_window(addr);
    if (err)
        return err;

    addr &= SBSDIO_SB_OFT_ADDR_MASK;
    addr |= SBSDIO_SB_ACCESS_2_4B_FLAG;

    err = brcmf_sdiod_skbuff_read(2, addr, pkt);

    return  err;
}

int brcmf_sdiod_recv_buf(uint8_t *buf, uint nbytes)
{
    struct sk_buff mypkt = {0};

    mypkt.data = buf;
    mypkt.len = nbytes;

    return brcmf_sdiod_recv_pkt(&mypkt);
}

static void brcmf_sdio_rxfail(bool abort, bool rtx)
{
    struct brcmf_core *core = bus->sdio_core;
    uint retries = 0;
    uint16_t lastrbc;
    uint8_t hi, lo;
    int err;

    if (abort)
        brcmf_sdiod_func0_wb(SDIO_CCCR_ABORT, 2, NULL);

    brcmf_sdiod_writeb(SBSDIO_FUNC1_FRAMECTRL, 1, &err);

    /* Wait until the packet has been flushed (device/FIFO stable) */
    for (lastrbc = retries = 0xffff; retries > 0; retries--) {
        hi = brcmf_sdiod_readb(SBSDIO_FUNC1_RFRAMEBCHI, &err);
        lo = brcmf_sdiod_readb(SBSDIO_FUNC1_RFRAMEBCLO, &err);

        if ((hi == 0) && (lo == 0))
            break;

        if ((hi > (lastrbc >> 8)) && (lo > (lastrbc & 0x00ff))) {
            brcm_log("count growing: last 0x%04x now 0x%04x\n",
                  lastrbc, (hi << 8) + lo);
        }
        lastrbc = (hi << 8) + lo;
    }

    if (!retries)
        brcm_log("count never zeroed: last 0x%04x\n", lastrbc);

    if (rtx) {
        brcmf_sdiod_writel(core->base + SD_REG(tosbmailbox),
                   SMB_NAK, &err);

        if (err == 0) {
            bus->rxskip = true;
            bus->rxskip_usec = brcmf_now_usec();
        }
    }

    /* Clear partial in any case */
    bus->cur_read.len = 0;
    bus->rx_fail_count++;
    if (bus->state == CONNECTED &&
            bus->rx_fail_count >= BRCMF_RX_FAIL_RECOVER_THRESHOLD) {
        brcmf_mark_disconnected("rxfail threshold", 0, bus->rx_fail_count, 0);
        bus->rx_fail_count = 0;
    }
}

extern void
hexdump(const char* lable, const void *data, size_t size);

static int brcmf_sdio_hdparse(uint8_t *header,
                  struct brcmf_sdio_hdrinfo *rd,
                  enum brcmf_sdio_frmtype type)
{
    uint16_t len, checksum;
    uint8_t rx_seq, fc, tx_seq_max;
    uint32_t swheader;

    //hexdump("packet header", header, 64);

    /* hw header */
    len = get_unaligned_le16(header);
    checksum = get_unaligned_le16(header + sizeof(uint16_t));
    /* All zero means no more to read */
    if (!(len | checksum)) {
        bus->rxpending = false;
        bus->rxpending_since_ms = 0;
        return -ENODATA;
    }
    if ((uint16_t)(~(len ^ checksum))) {
        brcm_log("HW header checksum error\n");
        brcmf_sdio_rxfail(false, true);
        return -EIO;
    }
    if (len < SDPCM_HDRLEN) {
        brcm_log("HW header length error\n");
        return -EPROTO;
    }
    if (type == BRCMF_SDIO_FT_SUPER &&
        (roundup(len, bus->blocksize) != rd->len)) {
        brcm_log("HW superframe header length error\n");
        return -EPROTO;
    }
    if (type == BRCMF_SDIO_FT_SUB && len > rd->len) {
        brcm_log("HW subframe header length error\n");
        return -EPROTO;
    }
    rd->len = len;

    /* software header */
    header += SDPCM_HWHDR_LEN;
    swheader = le32_to_cpu(*(__le32 *)header);
    if (type == BRCMF_SDIO_FT_SUPER && SDPCM_GLOMDESC(header)) {
        brcm_log("Glom descriptor found in superframe head\n");
        rd->len = 0;
        return -EINVAL;
    }
    rx_seq = (uint8_t)(swheader & SDPCM_SEQ_MASK);
    rd->channel = (swheader & SDPCM_CHANNEL_MASK) >> SDPCM_CHANNEL_SHIFT;
    /*
     * Glommed transfers (glom descriptor or superframe on the glom
     * channel) are not supported by this host: preinit disables them
     * via "bus:txglom"=0, but a firmware that ignores/rejects the
     * iovar could still emit one. NAK it so the dongle recomposes and
     * resends the contained frames individually. Previously only
     * gloms larger than MAX_RX_DATASZ were caught ("HW header length
     * too long") and no retransmission was requested, so the data was
     * lost silently; smaller gloms were delivered as garbage frames.
     */
    if (type == BRCMF_SDIO_FT_NORMAL && rd->channel == SDPCM_GLOM_CHANNEL) {
        brcm_log("glommed frame rejected (len=%d), NAK for rtx\n", len);
        brcmf_sdio_rxfail(true, true);
        rd->len = 0;
        return -EPROTO;
    }
    if (len > MAX_RX_DATASZ && rd->channel != SDPCM_CONTROL_CHANNEL &&
        type != BRCMF_SDIO_FT_SUPER) {
        brcm_log("HW header length too long (len=%d ch=%d), NAK for rtx\n",
                len, rd->channel);
        brcmf_sdio_rxfail(true, true);
        rd->len = 0;
        return -EPROTO;
    }
    if (type == BRCMF_SDIO_FT_SUPER && rd->channel != SDPCM_GLOM_CHANNEL) {
        brcm_log("Wrong channel for superframe\n");
        rd->len = 0;
        return -EINVAL;
    }
    if (type == BRCMF_SDIO_FT_SUB && rd->channel != SDPCM_DATA_CHANNEL &&
        rd->channel != SDPCM_EVENT_CHANNEL) {
        brcm_log("Wrong channel for subframe\n");
        rd->len = 0;
        return -EINVAL;
    }
    rd->dat_offset = brcmf_sdio_getdatoffset(header);
    if (rd->dat_offset < SDPCM_HDRLEN || rd->dat_offset > rd->len) {
        brcm_log("seq %d: bad data offset\n", rx_seq);
        brcmf_sdio_rxfail(false, false);
        rd->len = 0;
        return -ENXIO;
    }
    if (rd->seq_num != rx_seq) {
        rd->seq_num = rx_seq;
    }
    /* no need to check the reset for subframe */
    if (type == BRCMF_SDIO_FT_SUB)
        return 0;
    rd->len_nxtfrm = (swheader & SDPCM_NEXTLEN_MASK) >> SDPCM_NEXTLEN_SHIFT;
    if (rd->len_nxtfrm << 4 > MAX_RX_DATASZ) {
        /* only warm for NON glom packet */
        if (rd->channel != SDPCM_GLOM_CHANNEL)
            brcm_log("seq %d: next length error\n", rx_seq);
        rd->len_nxtfrm = 0;
    }
    swheader = le32_to_cpu(*(__le32 *)(header + 4));
    fc = swheader & SDPCM_FCMASK_MASK;
    bus->flowcontrol = fc;
    tx_seq_max = (swheader & SDPCM_WINDOW_MASK) >> SDPCM_WINDOW_SHIFT;
    if ((uint8_t)(tx_seq_max - bus->tx_seq) > 0x40) {
        brcm_log("seq %d: max tx seq number error\n", rx_seq);
        tx_seq_max = bus->tx_seq + 2;
    }
    bus->tx_max = tx_seq_max;
    //brcm_log("recv hdr: len:%d seq:%d ch:%d off:%d next:%d max:%d\n", len, rx_seq, rd->channel, rd->dat_offset, rd->len_nxtfrm, tx_seq_max);
    //recv hdr: len:12 seq:0 ch:1 off:12 next:0 max:25
    return 0;
}

/* Pad read to blocksize for efficiency */
static void brcmf_sdio_pad(uint16_t *pad, uint16_t *rdlen)
{
    if (bus->blocksize && *rdlen > bus->blocksize) {
        *pad = bus->blocksize - (*rdlen % bus->blocksize);
        if (*pad <= bus->blocksize && *pad < bus->blocksize &&
            *rdlen + *pad + BRCMF_FIRSTREAD < MAX_RX_DATASZ)
            *rdlen += *pad;
    } else if (*rdlen % bus->head_align) {
        *rdlen += bus->head_align - (*rdlen % bus->head_align);
    }
}

static void pkt_align(struct sk_buff *p, int len, int align)
{
    uint datalign;
    datalign = (unsigned long)(p->data);
    datalign = roundup(datalign, (align)) - datalign;
    if (datalign)
        skb_pull(p, datalign);
    skb_trim(p, len);
}

#define MAXCTL 1024*9

static void
brcmf_sdio_read_control(uint8_t *hdr, int len, int doff)
{
    int rdlen, pad, sdret;
    uint8_t *buf = bus->rxctl;

    //TODO: 
    //for debug
    memset(buf, 0, len);
    /* Copy the already-read portion over */
    memcpy(buf, hdr, BRCMF_FIRSTREAD);
    if (len <= BRCMF_FIRSTREAD)
        goto gotpkt;

    /* Raise rdlen to next SDIO block to avoid tail command */
    rdlen = len - BRCMF_FIRSTREAD;
    if (bus->roundup && bus->blocksize && (rdlen > bus->blocksize)) {
        pad = bus->blocksize - (rdlen % bus->blocksize);
        if ((pad <= bus->roundup) && (pad < bus->blocksize) &&
            ((len + pad) < MAXCTL))
            rdlen += pad;
    } else if (rdlen % bus->head_align) {
        rdlen += bus->head_align - (rdlen % bus->head_align);
    }

    /* Drop if the read is too big or it exceeds our maximum */
    if ((rdlen + BRCMF_FIRSTREAD) > MAXCTL) {
        brcm_log("%d-byte control read exceeds %d-byte buffer\n",
              rdlen, MAXCTL);
        brcmf_sdio_rxfail(false, false);
        goto done;
    }

    if ((len - doff) > MAXCTL) {
        brcm_log("%d-byte ctl frame (%d-byte ctl data) exceeds %d-byte limit\n",
              len, len - doff, MAXCTL);
        brcmf_sdio_rxfail(false, false);
        goto done;
    }

    /* Read remain of frame body */
    sdret = brcmf_sdiod_recv_buf(buf + BRCMF_FIRSTREAD, rdlen);

    /* Control frame failures need retransmission */
    if (sdret < 0) {
        brcm_log("read %d control bytes failed: %d\n",
              rdlen, sdret);
        brcmf_sdio_rxfail(true, true);
        goto done;
    } //else
        //memcpy(buf + BRCMF_FIRSTREAD, rbuf, rdlen);

gotpkt:
    /* Point to valid data and indicate its length */
    pthread_mutex_lock(&brcm_ctrl_mutex);
    if (bus->rxlen) {
        brcm_log("last control frame is being processed.\n");
        pthread_mutex_unlock(&brcm_ctrl_mutex);
        goto done;
    }
    bus->rxlen = len;
    bus->rxdoff = doff;
    pthread_mutex_unlock(&brcm_ctrl_mutex);

    //brcm_log("read control pack len:%d off:%d\n", len, doff);
done:
    return;
}

struct brcmf_event_msg {
    uint16_t version;
    uint16_t flags;
    uint32_t event_code;
    uint32_t status;
    uint32_t reason;
    s32 auth_type;
    uint32_t datalen;
    uint8_t addr[6];
    char ifname[16];
    uint8_t ifidx;
    uint8_t bsscfgidx;
};

struct ethhdr {
    unsigned char   h_dest[6];   /* destination eth addr */
    unsigned char   h_source[6]; /* source ether addr    */
    __be16      h_proto;        /* packet type ID field */
} __attribute__((packed));

struct brcm_ethhdr {
    __be16 subtype;
    __be16 length;
    uint8_t version;
    uint8_t oui[3];
    __be16 usr_subtype;
} __attribute__((packed));

struct brcmf_event_msg_be {
    __be16 version;
    __be16 flags;
    __be32 event_type;
    __be32 status;
    __be32 reason;
    __be32 auth_type;
    __be32 datalen;
    uint8_t addr[6];
    char ifname[16];
    uint8_t ifidx;
    uint8_t bsscfgidx;
} __attribute__((packed));

struct brcmf_if_event {
    uint8_t ifidx;
    uint8_t action;
    uint8_t flags;
    uint8_t bsscfgidx;
    uint8_t role;
} __attribute__((packed));

/**
 * struct brcmf_event - contents of broadcom event packet.
 *
 * @eth: standard ether header.
 * @hdr: broadcom specific ether header.
 * @msg: common part of the actual event message.
 */
struct brcmf_event {
    struct ethhdr eth;
    struct brcm_ethhdr hdr;
    struct brcmf_event_msg_be msg;
} __attribute__((packed));

struct brcmf_bss_info_le {
    __le32 version;     /* version field */
    __le32 length;      /* byte length of data in this record,
                 * starting at version and including IEs
                 */
    uint8_t BSSID[6];
    __le16 beacon_period;   /* units are Kusec */
    __le16 capability;  /* Capability information */
    uint8_t SSID_len;
    const char SSID[32];
    struct {
        __le32 count;   /* # rates in this set */
        uint8_t rates[16]; /* rates in 500kbps units w/hi bit set if basic */
    } rateset;      /* supported rates */
    __le16 chanspec;    /* chanspec for bss */
    __le16 atim_window; /* units are Kusec */
    uint8_t dtim_period; /* DTIM period */
    __le16 RSSI;        /* receive signal strength (in dBm) */
    s8 phy_noise;       /* noise (in dBm) */

    uint8_t n_cap;       /* BSS is 802.11N Capable */
    /* 802.11N BSS Capabilities (based on HT_CAP_*): */
    __le32 nbss_cap;
    uint8_t ctl_ch;      /* 802.11N BSS control channel number */
    __le32 reserved32[1];   /* Reserved for expansion of BSS properties */
    uint8_t flags;       /* flags */
    uint8_t reserved[3]; /* Reserved for expansion of BSS properties */
    uint8_t basic_mcs[16]; /* 802.11N BSS required MCS set */

    __le16 ie_offset;   /* offset at which IEs start, from beginning */
    __le32 ie_length;   /* byte length of Information Elements */
    __le16 SNR;     /* average SNR of during frame reception */
    /* Add new fields here */
    /* variable length Information Elements */
};

struct brcmf_scan_results {
    uint32_t buflen;
    uint32_t version;
    uint32_t count;
    struct brcmf_bss_info_le bss_info_le[];
};

struct brcmf_escan_result_le {
    __le32 buflen;
    __le32 version;
    __le16 sync_id;
    __le16 bss_count;
    struct brcmf_bss_info_le bss_info_le;
};

#define DOT11_CAP_ESS        0x0001
#define DOT11_CAP_IBSS       0x0002
#define DOT11_CAP_PRIVACY    0x0010
#define WLAN_EID_RSN         48
#define WLAN_EID_VENDOR_SPECIFIC 221

struct brcmf_scan_security {
    bool privacy;
    bool has_wpa;
    bool has_wpa2;
    bool has_wpa3;
    bool has_psk;
    bool has_eap;
    bool has_sae;
    bool has_owe;
    bool has_ccmp;
    bool has_tkip;
    bool has_wep;
};

static const char *brcmf_scan_network_type(const struct brcmf_bss_info_le *info)
{
    uint16_t capability = le16_to_cpu(info->capability);

    if (capability & DOT11_CAP_ESS)
        return "infra";
    if (capability & DOT11_CAP_IBSS)
        return "adhoc";
    return "unknown";
}

static void brcmf_scan_note_cipher(struct brcmf_scan_security *sec,
        const uint8_t *suite, bool is_rsn)
{
    uint8_t type;

    if (!sec || !suite)
        return;
    if (is_rsn) {
        if (suite[0] != 0x00 || suite[1] != 0x0f || suite[2] != 0xac)
            return;
    } else {
        if (suite[0] != 0x00 || suite[1] != 0x50 || suite[2] != 0xf2)
            return;
    }

    type = suite[3];
    if (type == 2)
        sec->has_tkip = true;
    else if (type == 4)
        sec->has_ccmp = true;
    else if (type == 1 || type == 5)
        sec->has_wep = true;
    else if (type == 8 || type == 9)
        sec->has_ccmp = true;
}

static void brcmf_scan_note_akm(struct brcmf_scan_security *sec,
        const uint8_t *suite, bool is_rsn)
{
    uint8_t type;

    if (!sec || !suite)
        return;
    if (is_rsn) {
        if (suite[0] != 0x00 || suite[1] != 0x0f || suite[2] != 0xac)
            return;
    } else {
        if (suite[0] != 0x00 || suite[1] != 0x50 || suite[2] != 0xf2)
            return;
    }

    type = suite[3];
    if (type == 1)
        sec->has_eap = true;
    else if (type == 2)
        sec->has_psk = true;
    else if (type == 8)
        sec->has_sae = true;
    else if (type == 18)
        sec->has_owe = true;
}

static void brcmf_scan_parse_rsn_ie(const uint8_t *data, uint8_t len,
        struct brcmf_scan_security *sec)
{
    uint16_t count;
    const uint8_t *pos;
    const uint8_t *end;

    if (!sec || !data || len < 8)
        return;

    sec->has_wpa2 = true;
    pos = data + 2;
    end = data + len;

    if ((pos + 4) > end)
        return;
    brcmf_scan_note_cipher(sec, pos, true);
    pos += 4;

    if ((pos + 2) > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && (pos + 4) <= end) {
        brcmf_scan_note_cipher(sec, pos, true);
        pos += 4;
    }

    if ((pos + 2) > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && (pos + 4) <= end) {
        brcmf_scan_note_akm(sec, pos, true);
        pos += 4;
    }

    if (sec->has_sae || sec->has_owe)
        sec->has_wpa3 = true;
}

static void brcmf_scan_parse_wpa_ie(const uint8_t *data, uint8_t len,
        struct brcmf_scan_security *sec)
{
    uint16_t count;
    const uint8_t *pos;
    const uint8_t *end;

    if (!sec || !data || len < 12)
        return;
    if (data[0] != 0x00 || data[1] != 0x50 || data[2] != 0xf2 || data[3] != 0x01)
        return;

    sec->has_wpa = true;
    pos = data + 6;
    end = data + len;

    if ((pos + 4) > end)
        return;
    brcmf_scan_note_cipher(sec, pos, false);
    pos += 4;

    if ((pos + 2) > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && (pos + 4) <= end) {
        brcmf_scan_note_cipher(sec, pos, false);
        pos += 4;
    }

    if ((pos + 2) > end)
        return;
    count = (uint16_t)(pos[0] | (pos[1] << 8));
    pos += 2;
    while (count-- > 0 && (pos + 4) <= end) {
        brcmf_scan_note_akm(sec, pos, false);
        pos += 4;
    }
}

static void brcmf_scan_describe_security(const struct brcmf_bss_info_le *info,
        char *auth, size_t auth_len, char *cipher, size_t cipher_len)
{
    struct brcmf_scan_security sec = {0};
    uint16_t capability;
    uint16_t ie_offset;
    uint32_t ie_length;
    uint32_t info_length;
    const uint8_t *pos;
    const uint8_t *end;

    if (!auth || auth_len == 0 || !cipher || cipher_len == 0) {
        return;
    }
    auth[0] = '\0';
    cipher[0] = '\0';
    if (!info)
        return;

    capability = le16_to_cpu(info->capability);
    sec.privacy = (capability & DOT11_CAP_PRIVACY) != 0;
    ie_offset = le16_to_cpu(info->ie_offset);
    ie_length = le32_to_cpu(info->ie_length);
    info_length = le32_to_cpu(info->length);

    if (ie_length > 0 && ie_offset < info_length && (uint32_t)ie_offset + ie_length <= info_length) {
        pos = ((const uint8_t *)info) + ie_offset;
        end = pos + ie_length;
        while ((pos + 2) <= end) {
            uint8_t id = pos[0];
            uint8_t len = pos[1];

            pos += 2;
            if ((pos + len) > end)
                break;
            if (id == WLAN_EID_RSN)
                brcmf_scan_parse_rsn_ie(pos, len, &sec);
            else if (id == WLAN_EID_VENDOR_SPECIFIC)
                brcmf_scan_parse_wpa_ie(pos, len, &sec);
            pos += len;
        }
    }

    if (!sec.privacy && !sec.has_wpa && !sec.has_wpa2 && !sec.has_wpa3) {
        snprintf(auth, auth_len, "open");
    } else if (sec.has_wpa3) {
        if (sec.has_sae)
            snprintf(auth, auth_len, "wpa3-sae");
        else if (sec.has_owe)
            snprintf(auth, auth_len, "wpa3-owe");
        else
            snprintf(auth, auth_len, "wpa3");
    } else if (sec.has_wpa2 && sec.has_wpa) {
        if (sec.has_psk)
            snprintf(auth, auth_len, "wpa/wpa2-psk");
        else if (sec.has_eap)
            snprintf(auth, auth_len, "wpa/wpa2-eap");
        else
            snprintf(auth, auth_len, "wpa/wpa2");
    } else if (sec.has_wpa2) {
        if (sec.has_psk)
            snprintf(auth, auth_len, "wpa2-psk");
        else if (sec.has_eap)
            snprintf(auth, auth_len, "wpa2-eap");
        else
            snprintf(auth, auth_len, "wpa2");
    } else if (sec.has_wpa) {
        if (sec.has_psk)
            snprintf(auth, auth_len, "wpa-psk");
        else if (sec.has_eap)
            snprintf(auth, auth_len, "wpa-eap");
        else
            snprintf(auth, auth_len, "wpa");
    } else if (sec.privacy) {
        snprintf(auth, auth_len, "wep");
    } else {
        snprintf(auth, auth_len, "unknown");
    }

    if (sec.has_ccmp && sec.has_tkip)
        snprintf(cipher, cipher_len, "ccmp/tkip");
    else if (sec.has_ccmp)
        snprintf(cipher, cipher_len, "ccmp");
    else if (sec.has_tkip)
        snprintf(cipher, cipher_len, "tkip");
    else if (sec.has_wep || (sec.privacy && !sec.has_wpa && !sec.has_wpa2 && !sec.has_wpa3))
        snprintf(cipher, cipher_len, "wep");
    else if (!sec.privacy)
        snprintf(cipher, cipher_len, "none");
    else
        snprintf(cipher, cipher_len, "unknown");
}

static void brcmf_scan_cache_clear(void)
{
    if (!bus)
        return;

    pthread_mutex_lock(&brcm_ctrl_mutex);
    bus->scan_count = 0;
    memset(bus->scan_cache, 0, sizeof(bus->scan_cache));
    pthread_mutex_unlock(&brcm_ctrl_mutex);
}

static bool brcmf_is_hex_string(const char *s, size_t len)
{
    size_t i;

    if (!s)
        return false;

    for (i = 0; i < len; i++) {
        char c = s[i];

        if (!((c >= '0' && c <= '9') ||
                (c >= 'a' && c <= 'f') ||
                (c >= 'A' && c <= 'F')))
            return false;
    }
    return true;
}

static const char *brcmf_state_name(enum WL_STATE state)
{
    switch (state) {
    case IDLE:
        return "idle";
    case SCANNING:
        return "scanning";
    case CONNECTING:
        return "connecting";
    case CONNECTED:
        return "connected";
    case DISCONNECTED:
        return "disconnected";
    default:
        return "unknown";
    }
}

static void brcmf_format_hwaddr(const uint8_t *addr, char *out, size_t out_len)
{
    static const uint8_t zero_addr[6] = {0};

    if (!out || out_len == 0)
        return;

    out[0] = '\0';
    if (!addr || out_len < 18)
        return;
    if (memcmp(addr, zero_addr, sizeof(zero_addr)) == 0)
        return;

    snprintf(out, out_len, "%02x:%02x:%02x:%02x:%02x:%02x",
            addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
}

static bool brcmf_find_best_scan_cache_locked(const char *ssid, uint32_t *match_idx)
{
    bool found = false;
    int best_rssi = -32768;

    if (!bus || !ssid || ssid[0] == '\0' || !match_idx)
        return false;

    for (uint32_t i = 0; i < bus->scan_count; i++) {
        if (strcmp(bus->scan_cache[i].ssid, ssid) != 0)
            continue;
        if (!found || bus->scan_cache[i].rssi > best_rssi) {
            *match_idx = i;
            best_rssi = bus->scan_cache[i].rssi;
            found = true;
        }
    }
    return found;
}

static bool brcmf_manual_connect_guard_active(uint32_t now_ms)
{
    if (!bus)
        return false;
    if (bus->ssid[0] == '\0')
        return false;
    return bus->manual_connect_until_ms != 0 &&
        ((int32_t)(bus->manual_connect_until_ms - now_ms) > 0);
}

static void brcmf_scan_cache_store(struct brcmf_bss_info_le *info)
{
    char ssid[sizeof(info->SSID) + 1];
    char auth[32];
    char cipher[24];
    const char *type;
    uint8_t ssid_len;
    uint8_t channel;
    int rssi;
    uint32_t slot = BRCMF_SCAN_CACHE_MAX;

    if (!bus || !info)
        return;

    ssid_len = min_t(uint8_t, info->SSID_len, sizeof(info->SSID));
    memcpy(ssid, info->SSID, ssid_len);
    ssid[ssid_len] = '\0';
    if (ssid[0] == '\0')
        strcpy(ssid, "<hidden>");

    brcmf_scan_describe_security(info, auth, sizeof(auth), cipher, sizeof(cipher));
    type = brcmf_scan_network_type(info);
    channel = info->ctl_ch;
    if (channel == 0)
        channel = (uint8_t)(le16_to_cpu(info->chanspec) & 0xff);
    rssi = (int16_t)le16_to_cpu(info->RSSI);

    pthread_mutex_lock(&brcm_ctrl_mutex);
    for (uint32_t i = 0; i < bus->scan_count; i++) {
        if (memcmp(bus->scan_cache[i].bssid, info->BSSID, sizeof(info->BSSID)) == 0) {
            slot = i;
            break;
        }
    }
    if (slot == BRCMF_SCAN_CACHE_MAX) {
        if (bus->scan_count >= BRCMF_SCAN_CACHE_MAX) {
            pthread_mutex_unlock(&brcm_ctrl_mutex);
            return;
        }
        slot = bus->scan_count++;
    }

    memset(&bus->scan_cache[slot], 0, sizeof(bus->scan_cache[slot]));
    snprintf(bus->scan_cache[slot].ssid, sizeof(bus->scan_cache[slot].ssid), "%s", ssid);
    memcpy(bus->scan_cache[slot].bssid, info->BSSID, sizeof(info->BSSID));
    bus->scan_cache[slot].rssi = (int16_t)rssi;
    bus->scan_cache[slot].channel = channel;
    snprintf(bus->scan_cache[slot].type, sizeof(bus->scan_cache[slot].type), "%s", type);
    snprintf(bus->scan_cache[slot].auth, sizeof(bus->scan_cache[slot].auth), "%s", auth);
    snprintf(bus->scan_cache[slot].cipher, sizeof(bus->scan_cache[slot].cipher), "%s", cipher);
    pthread_mutex_unlock(&brcm_ctrl_mutex);
}

static void brcmf_append_scan_entry(json_var_t *json_var, uint32_t id)
{
    char bssid[18];
    json_var_t *item;

    if (!json_var || !bus || id >= bus->scan_count)
        return;

    snprintf(bssid, sizeof(bssid), "%02x:%02x:%02x:%02x:%02x:%02x",
            bus->scan_cache[id].bssid[0], bus->scan_cache[id].bssid[1],
            bus->scan_cache[id].bssid[2], bus->scan_cache[id].bssid[3],
            bus->scan_cache[id].bssid[4], bus->scan_cache[id].bssid[5]);
    item = json_var_new_obj(NULL, NULL);
    json_var_add(item, "id", json_var_new_int((int)id));
    json_var_add(item, "ssid", json_var_new_str(bus->scan_cache[id].ssid));
    json_var_add(item, "selected", json_var_new_bool(bus->ssid[0] != '\0' &&
                strcmp(bus->scan_cache[id].ssid, bus->ssid) == 0));
    json_var_add(item, "bssid", json_var_new_str(bssid));
    json_var_add(item, "rssi", json_var_new_int((int)bus->scan_cache[id].rssi));
    json_var_add(item, "channel", json_var_new_int((int)bus->scan_cache[id].channel));
    json_var_add(item, "type", json_var_new_str(bus->scan_cache[id].type));
    json_var_add(item, "auth", json_var_new_str(bus->scan_cache[id].auth));
    json_var_add(item, "cipher", json_var_new_str(bus->scan_cache[id].cipher));
    json_var_array_add(json_var, item);
}

static char *brcmf_format_scan_results(void)
{
    json_var_t *json_var;
    char *ret;
    uint32_t count;
    json_var = json_var_new_array();
    if (!json_var)
        return NULL;

    if (!bus) {
        ret = json_var_to_cstr(json_var);
        json_var_unref(json_var);
        return ret;
    }
    if (bus->init_failed) {
        ret = json_var_to_cstr(json_var);
        json_var_unref(json_var);
        return ret;
    }

    pthread_mutex_lock(&brcm_ctrl_mutex);
    count = bus->scan_count;
    for (uint32_t i = 0; i < count; i++) {
        brcmf_append_scan_entry(json_var, i);
    }
    pthread_mutex_unlock(&brcm_ctrl_mutex);
    ret = json_var_to_cstr(json_var);
    json_var_unref(json_var);
    return ret;
}

static void scan_result(struct brcmf_bss_info_le *info){
    char ssid[sizeof(info->SSID) + 1];
    uint8_t ssid_len;

    ssid_len = min_t(uint8_t, info->SSID_len, sizeof(info->SSID));
    memcpy(ssid, info->SSID, ssid_len);
    ssid[ssid_len] = '\0';

    brcmf_scan_cache_store(info);

    /* A manually chosen network outranks configured ones: once the user
     * picks an AP, auto selection sticks to it (while visible in scan
     * results) until another manual connect replaces it, instead of
     * reverting to the configured default behind the user's back. */
    if (brcm_manual_ssid[0] != '\0') {
        if (strcmp(ssid, brcm_manual_ssid) == 0) {
            memset(bus->ssid, 0, sizeof(bus->ssid));
            memcpy(bus->ssid, ssid, min_t(size_t, strlen(ssid), sizeof(bus->ssid) - 1));
        }
        return;
    }

    int idx = config_match_ssid(ssid);
        
    if(idx >= 0){
        if(strlen(bus->ssid) > 0){
            int old = config_match_ssid(bus->ssid);
            /* current ssid not in config: prefer the configured candidate */
            if(old >= 0 && config_get_priority(idx) >= config_get_priority(old))
                return;
        }
        memset(bus->ssid, 0, sizeof(bus->ssid));
        memcpy(bus->ssid, ssid, min_t(size_t, strlen(ssid), sizeof(bus->ssid) - 1));
    } 
}

static void scan_poll_results(void)
{
    return;
}

/*
 * While switching APs the driver issues BRCMF_C_DISASSOC on a live link;
 * the firmware answers with deauth/disassoc and link-down events that are
 * indistinguishable from a real link loss. Without a guard those events
 * drag the state machine out of CONNECTING (and clear the manual-connect
 * guard), so the join-success event of the new AP is dropped by the
 * state gate in mark_connected() and the switch only completes on a
 * later background auto-connect cycle -- the "second connect is slow"
 * symptom. Stamp the teardown and ignore link-loss events inside a short
 * window after it.
 */
#define BRCMF_SELF_DISASSOC_WINDOW_MS 3000U

void brcmf_note_self_disassoc(void)
{
    if (bus)
        bus->self_disassoc_ms = kernel_tic_ms(0);
}

static bool brcmf_self_disassoc_active(void)
{
    return bus != NULL && bus->self_disassoc_ms != 0 &&
        (kernel_tic_ms(0) - bus->self_disassoc_ms) < BRCMF_SELF_DISASSOC_WINDOW_MS;
}

void brcmf_rx_event( struct sk_buff *skb)
{
    struct brcmf_event *event;
    struct brcmf_event_msg emsg;
    struct brcmf_event_msg_be *emsg_be;
    uint8_t *data;
    uint8_t *data_end;
    uint32_t event_type;
    uint32_t event_status;
    uint32_t event_reason;
    uint32_t datalen;

    if (skb->len < (4 + sizeof(struct brcmf_event))) {
        skb_free(skb);
        return;
    }
    event = (struct brcmf_event *)(skb->data + 4); 
    emsg_be = &event->msg;

    emsg.version = be16_to_cpu(emsg_be->version);
    emsg.flags = be16_to_cpu(emsg_be->flags);
    emsg.event_code = be32_to_cpu(emsg_be->event_type);
    emsg.status = be32_to_cpu(emsg_be->status);
    emsg.reason = be32_to_cpu(emsg_be->reason);
    emsg.auth_type = be32_to_cpu(emsg_be->auth_type);
    emsg.datalen = be32_to_cpu(emsg_be->datalen);
    memcpy(emsg.addr, emsg_be->addr, 6);
    memcpy(emsg.ifname, emsg_be->ifname, sizeof(emsg.ifname));
    emsg.ifidx = emsg_be->ifidx;
    emsg.bsscfgidx = emsg_be->bsscfgidx;

    event_type = emsg.event_code;
    event_status = emsg.status;
    event_reason = emsg.reason;
    data = (uint8_t *)(event + 1);
    datalen = emsg.datalen;
    data_end = skb->data + skb->len;
    if (data + datalen > data_end)
        datalen = data_end > data ? (uint32_t)(data_end - data) : 0;

    if(event_type == BRCMF_E_ESCAN_RESULT){
        struct brcmf_escan_result_le *result;
        uint8_t *pos;
        uint8_t *end;
        uint32_t count;

        if (datalen < WL_ESCAN_RESULTS_FIXED_SIZE)
            goto done;

        result = (struct brcmf_escan_result_le *)data;
        count = le16_to_cpu(result->bss_count);
        pos = (uint8_t *)&result->bss_info_le;
        end = data + datalen;
        for (uint32_t i = 0; i < count; i++) {
            struct brcmf_bss_info_le *info;
            uint32_t length;

            if ((pos + sizeof(struct brcmf_bss_info_le)) > end)
                break;
            info = (struct brcmf_bss_info_le *)pos;
            length = le32_to_cpu(info->length);
            if (length < sizeof(struct brcmf_bss_info_le) || (pos + length) > end)
                break;
            scan_result(info);
            pos += length;
        }
    }else if(event_type == BRCMF_E_SCAN_COMPLETE){
        bus->scan_results_ready = true;
        bus->scan_cache_ms = kernel_tic_ms(0);
        /* event context (inside readframes/DPC): never issue the mpc dcmd
           inline -- brcmf_sdio_bus_txctl spins a nested DPC that would
           corrupt the live cur_read of the outer readframes pass; flag it
           for the worker instead */
        if (bus->state != SCANNING)
            bus->mpc_restore_pending = true;
    }else if(event_type == BRCMF_E_IF){
        if (datalen < sizeof(struct brcmf_if_event))
            goto done;
    }else if((event_type == BRCMF_E_SET_SSID ||
              event_type == BRCMF_E_ASSOC) &&
             event_status == BRCMF_E_STATUS_SUCCESS){
        /* Join/assoc success must not require the LINK flag: some
         * firmwares report SET_SSID success without it, and dropping
         * that event left a manual connect stuck in CONNECTING until
         * the 15s timeout with no visible result. mark_connected() is
         * state-gated, so stray successes outside a join are ignored. */
        brcmf_mark_connected();
    }else if((event_type == BRCMF_E_LINK ||
              event_type == BRCMF_E_ROAM) &&
             event_status == BRCMF_E_STATUS_SUCCESS &&
             (emsg.flags & BRCMF_EVENT_MSG_LINK)){
        brcmf_mark_connected();
    }else if((event_type == BRCMF_E_DEAUTH ||
              event_type == BRCMF_E_DEAUTH_IND ||
              event_type == BRCMF_E_DISASSOC ||
              event_type == BRCMF_E_DISASSOC_IND) &&
             bus->state == CONNECTED){
        /* Link loss on a live session. While CONNECTING these events are
         * normal join byproducts (our own DISASSOC teardown in connect(),
         * or the AP answering deauth reason 2 mid-handshake while the
         * firmware supplicant retries auth internally); aborting the join
         * on them made every auto-connect restart with a fresh DISASSOC,
         * which re-provoked the AP and looped "link/setup failed" resets
         * for minutes. The definitive join verdict is the failure status
         * event below plus the connect timeout. */
        if (!brcmf_self_disassoc_active())
            brcmf_mark_disconnected("deauth/disassoc", event_type, event_status, event_reason);
    }else if((event_type == BRCMF_E_SET_SSID ||
              event_type == BRCMF_E_ASSOC ||
              event_type == BRCMF_E_AUTH ||
              event_type == BRCMF_E_ROAM) &&
             event_status != BRCMF_E_STATUS_SUCCESS &&
             bus->state == CONNECTING){
        brcmf_mark_disconnected("link/setup failed", event_type, event_status, event_reason);
    }else if(event_type == BRCMF_E_LINK &&
             (event_status != BRCMF_E_STATUS_SUCCESS ||
              !(emsg.flags & BRCMF_EVENT_MSG_LINK)) &&
             bus->state == CONNECTED){
        if (!brcmf_self_disassoc_active())
            brcmf_mark_disconnected("link/setup failed", event_type, event_status, event_reason);
    }
done:
    skb_free(skb);
}

void brcmf_rx_frame(struct sk_buff *skb)
{
    bool critical;
    bool evicted = false;
    uint32_t doff;

    /*
     * BDC header: flags(1) priority(1) flags2(1) data_offset(1, in
     * 4-byte words). The firmware regularly emits header-only frames
     * that carry nothing but the SDPCM credit/flow-control update
     * already consumed by hdparse. Pulling a fixed 4 bytes used to
     * enqueue those as zero-length frames: queue_buffer_push()
     * returned 0, which was miscounted as "rx_queue overflow" (drops
     * logged with a near-empty queue), and the empty entry made
     * netd's drain loop stop early, stalling real frames behind it.
     * A short frame with skb->len < 4 would even underflow the
     * unsigned length in skb_pull(). Parse the header properly and
     * hand the stack only frames that hold at least an ether header.
     */
    if (skb->len < 4) {
        skb_free(skb);
        return;
    }
    doff = 4 + ((uint32_t)skb->data[3] << 2);
    if (skb->len < doff || skb->len - doff < 14) {
        skb_free(skb);
        return;
    }
    skb_pull(skb, doff);
    critical = brcmf_eth_is_critical(skb->data, skb->len);
    if (brcmf_should_drop_rx_packet(skb->data, skb->len,
            queue_buffer_check(bus->rx_queue))) {
        skb_free(skb);
        return;
    }
    ipc_disable();
    int pushed = critical ?
            brcmf_rx_queue_push_critical(bus->rx_queue, skb->data, skb->len, &evicted) :
            queue_buffer_push(bus->rx_queue, skb->data, skb->len);
    int depth = queue_buffer_check(bus->rx_queue);
    ipc_enable();
    if (depth >= brcmf_rx_queue_pause_depth())
        brcmf_rx_queue_pause_reads();
    if (pushed == 0) {
        bus->rx_queue_drops++;
        brcmf_note_queue_drop("rx_queue", bus->rx_queue_drops,
                depth);
        /*
         * Frame dropped: don't wake the reader. Under a broadcast
         * storm the queue stays full for long stretches, and waking
         * the consumer per dropped frame just burns CPU in both
         * processes without making any progress.
         */
    } else {
        if (evicted) {
            bus->rx_queue_drops++;
            brcmf_note_queue_drop("rx_queue", bus->rx_queue_drops, depth);
        }
        bus->rx_fail_count = 0;
        brcmf_stat.rx_frames++;
        /*
         * Edge-trigger the reader wakeup instead of firing it per frame.
         *
         * netd opens this device O_NONBLOCK and polls it (tap_select()
         * dev_cntl plus non-blocking read()s), so it never parks on the read
         * wait queue and these wakeups woke nobody. Each one was still a
         * blocking IPC to vfsd that took vfsd's global write lock
         * (_vfs_lock), issued from this SDIO RX pump thread -- at ~720
         * frames/s that is 720 pointless global-lock acquisitions per second
         * plus 720 times the pump stalled on an IPC round trip.
         *
         * depth == 1 is the only transition a parked reader can miss: it
         * means this frame found the queue empty, so it is the edge from
         * "nothing to read" to "something to read". Anything deeper is
         * already visible to a poller through net_check_poll_events(), which
         * recomputes the event mask from brcm_check_data() on every poll.
         * A reader that parks anyway and then stalls is covered by
         * brcmf_maybe_kick_reader(), which runs every worker iteration and
         * re-issues the RD wakeup once the dequeue has been stalled for
         * BRCMF_RX_READER_KICK_STALL_MS.
         */
        if (depth == 1)
            brcm_wakeup_dev(VFS_EVT_RD);
    }
    skb_free(skb);
}

static uint brcmf_sdio_readframes(uint maxframes)
{
    struct sk_buff *pkt;        /* Packet for event or data frames */
    uint16_t pad;        /* Number of pad bytes to read */
    uint rxleft = 0;    /* Remaining number of frames allowed */
    int ret;        /* Return code from calls */
    uint rxcount = 0;   /* Total frames read */
    struct brcmf_sdio_hdrinfo *rd = &bus->cur_read, rd_new;
    uint8_t head_read = 0;



    /* Not finished unless we encounter no more frames indication */
    bus->rxpending = true;
    if (bus->rxpending_since_ms == 0)
        bus->rxpending_since_ms = kernel_tic_ms(0);

    for (rd->seq_num = bus->rx_seq, rxleft = maxframes;
         !bus->rxskip && rxleft;
         rd->seq_num++, rxleft--) {

        if (brcmf_rx_queue_should_pause())
            break;

        rd->len_left = rd->len;
        /* read header first for unknow frame length */
        if (!rd->len) {
            ret = brcmf_sdiod_recv_buf(
                           bus->rxhdr, BRCMF_FIRSTREAD);
            if (ret < 0) {
                /* Retry transient SDIO errors before escalating */
                int hdr_retry;
                for (hdr_retry = 0; hdr_retry < 3 && ret < 0; hdr_retry++) {
                    usleep(200);
                    ret = brcmf_sdiod_recv_buf(
                                   bus->rxhdr, BRCMF_FIRSTREAD);
                }
                if (ret < 0) {
                    brcm_log("RXHEADER FAILED after retries: %d\n", ret);
                    brcmf_sdio_rxfail(true, true);
                    continue;
                }
            }


            if (brcmf_sdio_hdparse(bus->rxhdr, rd,
                           BRCMF_SDIO_FT_NORMAL)) {
                if (!bus->rxpending)
                    break;
                else
                    continue;
            }

            if (rd->channel == SDPCM_CONTROL_CHANNEL) {
                brcmf_sdio_read_control(bus->rxhdr,
                            rd->len,
                            rd->dat_offset);
                /* prepare the descriptor for the next read */
                rd->len = rd->len_nxtfrm << 4;
                rd->len_nxtfrm = 0;
                /* treat all packet as event if we don't know */
                rd->channel = SDPCM_EVENT_CHANNEL;
                continue;
            }
            rd->len_left = rd->len > BRCMF_FIRSTREAD ?
                       rd->len - BRCMF_FIRSTREAD : 0;
            head_read = BRCMF_FIRSTREAD;
        }

        brcmf_sdio_pad(&pad, &rd->len_left);

        pkt = skb_alloc(rd->len_left + head_read + ALIGNMENT);
        if (!pkt) {
            /* Give up on data, request rtx of events */
            brcm_log("brcmu_pkt_buf_get_skb failed\n");
            brcmf_sdio_rxfail(false,
                        RETRYCHAN(rd->channel));
            continue;
        }
        skb_put(pkt, rd->len_left + head_read + ALIGNMENT);
        skb_pull(pkt, head_read);
        pkt_align(pkt, rd->len_left, ALIGNMENT);
        ret = brcmf_sdiod_recv_pkt(pkt);

        if (ret < 0) {
            brcm_log("read %d bytes from channel %d failed: %d\n",
                  rd->len, rd->channel, ret);
            skb_free(pkt);
            brcmf_sdio_rxfail(true,
                        RETRYCHAN(rd->channel));
            continue;
        }

        if (head_read) {
            skb_push(pkt, head_read);
            memcpy(pkt->data, bus->rxhdr, head_read);
            head_read = 0;
        } else {
            memcpy(bus->rxhdr, pkt->data, SDPCM_HDRLEN);
            rd_new.seq_num = rd->seq_num;
            if (brcmf_sdio_hdparse(bus->rxhdr, &rd_new,
                           BRCMF_SDIO_FT_NORMAL)) {
                rd->len = 0;
                brcmf_sdio_rxfail(true, true);
                skb_free(pkt);
                continue;
            }
            if (rd->len != roundup(rd_new.len, 16)) {
                brcm_log("frame length mismatch:read %d, should be %d\n",
                      rd->len,
                      roundup(rd_new.len, 16) >> 4);
                rd->len = 0;
                brcmf_sdio_rxfail(true, true);
                skb_free(pkt);
                continue;
            }
            rd->len_nxtfrm = rd_new.len_nxtfrm;
            rd->channel = rd_new.channel;
            rd->dat_offset = rd_new.dat_offset;

            if (rd_new.channel == SDPCM_CONTROL_CHANNEL) {
                brcm_log("readahead on control packet %d?\n",
                      rd_new.seq_num);
                /* Force retry w/normal header read */
                rd->len = 0;
                brcmf_sdio_rxfail(false, true);
                skb_free(pkt);
                continue;
            }
        }

        skb_trim(pkt, rd->len);
        skb_pull(pkt, rd->dat_offset);
        bus->last_rx_success_ms = kernel_tic_ms(0);
        bus->rxpending_since_ms = 0;
        if (pkt->len == 0)
            skb_free(pkt);
        else if (rd->channel == SDPCM_EVENT_CHANNEL)
            brcmf_rx_event(pkt);
        else
            brcmf_rx_frame(pkt);

        /* prepare the descriptor for the next read */
        rd->len = rd->len_nxtfrm << 4;
        rd->len_nxtfrm = 0;
        /* treat all packet as event if we don't know */
        rd->channel = SDPCM_EVENT_CHANNEL;
    }

    rxcount = maxframes - rxleft;
    // else
    //     brcm_log("processed %d frames\n", rxcount);
    /* Back off rxseq if awaiting rtx, update rx_seq */
    if (bus->rxskip)
        rd->seq_num--;
    bus->rx_seq = rd->seq_num;

    return rxcount;
}


static uint32_t brcmf_sdio_hostmail(void)
{
    struct brcmf_core *core = bus->sdio_core;
    uint32_t intstatus = 0;
    uint32_t hmb_data;
    int ret;

    /* Read mailbox data and ack that we did so */
    hmb_data = brcmf_sdiod_readl(core->base + SD_REG(tohostmailboxdata),&ret);

    if (!ret)
        brcmf_sdiod_writel(core->base + SD_REG(tosbmailbox), SMB_INT_ACK, &ret);

    //bus->sdcnt.f1regdata += 2;

    /* dongle indicates the firmware has halted/crashed */
    if (hmb_data & HMB_DATA_FWHALT) {
        brcm_log("mailbox indicates firmware halted\n");
        brcmf_mark_disconnected("firmware halted", BRCMF_E_RESET_COMPLETE,
                BRCMF_E_STATUS_ERROR, HMB_DATA_FWHALT);
    }

    /* Dongle recomposed rx frames, accept them again */
    if (hmb_data & HMB_DATA_NAKHANDLED) {
        if (!bus->rxskip)
            brcm_log("unexpected NAKHANDLED!\n");

        bus->rxskip = false;
        intstatus |= I_HMB_FRAME_IND;
    }

    /*
     * DEVREADY does not occur with gSPI.
     */
    if (hmb_data & (HMB_DATA_DEVREADY)) {
        uint32_t shared_addr;
        struct sdpcm_shared sh;
        if (brcmf_sdio_shared_addr_ready(&shared_addr) &&
            brcmf_sdio_readshared(&sh) == 0) {
            brcm_console_init(sh.console_addr);
        }
    }

    /* Shouldn't be any others */
    if (hmb_data & ~(HMB_DATA_DEVREADY |
             HMB_DATA_NAKHANDLED |
             HMB_DATA_FC |
             HMB_DATA_FWREADY |
             HMB_DATA_FWHALT |
             HMB_DATA_FCDATA_MASK | HMB_DATA_VERSION_MASK))
        brcm_log("Unknown mailbox data content: 0x%02x\n",
              hmb_data);

    return intstatus;
}

/*
 * Fetch pending TX credits from the firmware directly (Linux brcmfmac-style
 * credit poll). SDPCM credits normally arrive piggybacked in the swheader of
 * firmware RX frames, but bulk upload pushes far more frames than the peer
 * ACKs return, so the piggyback supply starves the pipeline while the
 * firmware still has room in its F2 FIFO. The F1 WFRAMEBC registers hold the
 * number of frames the host may still write; reading them is side-effect
 * free. Same sanity bound as brcmf_sdio_hdparse(): a window beyond 0x40
 * frames is treated as bogus and left untouched.
 */
static void brcmf_sdio_credit_poll(void)
{
    uint8_t hi, lo;
    uint32_t count;

    hi = brcmf_sdiod_readb(SBSDIO_FUNC1_WFRAMEBCHI, NULL);
    lo = brcmf_sdiod_readb(SBSDIO_FUNC1_WFRAMEBCLO, NULL);
    count = ((uint32_t)hi << 8) | lo;
    if (count == 0 || count > 0x40)
        return;
    bus->tx_max = (uint8_t)(bus->tx_seq + count);
    if ((uint8_t)(bus->tx_max - bus->tx_seq) > 0x40)
        bus->tx_max = (uint8_t)(bus->tx_seq + 2);
    bus->tx_starving = false;
}

/* To check if there's window offered */
static bool txctl_ok(void)
{
    uint8_t tx_credit;

    if (!bus)
        return false;

    tx_credit = (uint8_t)(bus->tx_max - bus->tx_seq);
    if (tx_credit != 0 && ((tx_credit & 0x80) == 0)) {
        bus->tx_starving = false;
        return true;
    }

    /*
     * Window exhausted (or wrapped bogus): ask the firmware for credits
     * before giving up. Without this the only credit source is incoming
     * RX frame headers, and bulk TX outruns the ACK-return stream.
     */
    brcmf_sdio_credit_poll();
    tx_credit = (uint8_t)(bus->tx_max - bus->tx_seq);
    if (tx_credit != 0 && ((tx_credit & 0x80) == 0)) {
        bus->tx_starving = false;
        return true;
    }

    /* Credits exhausted — track starvation duration */
    if (!bus->tx_starving) {
        bus->tx_starving = true;
        bus->tx_starve_usec = brcmf_now_usec();
        return false;
    }

    /* Allow TX after 500ms starvation to break deadlock */
    if (brcmf_elapsed_usec(bus->tx_starve_usec, brcmf_now_usec()) > 500000) {
        bus->tx_starving = false;
        return true;
    }

    return false;
}

static inline void brcmf_sdio_update_hwhdr(uint8_t *header, uint16_t frm_length)
{
    *(__le16 *)header = cpu_to_le16(frm_length);
    *(((__le16 *)header) + 1) = cpu_to_le16(~frm_length);
}

static void brcmf_sdio_hdpack(uint8_t *header,
                  struct brcmf_sdio_hdrinfo *hd_info)
{
    uint32_t hdrval;
    uint8_t hdr_offset;

    brcmf_sdio_update_hwhdr(header, hd_info->len);
    hdr_offset = SDPCM_HWHDR_LEN;
 
    hdrval = hd_info->seq_num;
    hdrval |= (hd_info->channel << SDPCM_CHANNEL_SHIFT) &
          SDPCM_CHANNEL_MASK;
    hdrval |= (hd_info->dat_offset << SDPCM_DOFFSET_SHIFT) &
          SDPCM_DOFFSET_MASK;
    *((__le32 *)(header + hdr_offset)) = cpu_to_le32(hdrval);
    *(((__le32 *)(header + hdr_offset)) + 1) = 0;
}

int brcmf_sdiod_send_buf(uint8_t *buf, uint nbytes)
{
    struct sk_buff mypkt = {0};
    uint32_t addr = bus->cc_core->base;
    int err;

    mypkt.data = buf;
    mypkt.len = nbytes;

    err = brcmf_sdiod_set_backplane_window(addr);
    if (err)
        return err;

    addr &= SBSDIO_SB_OFT_ADDR_MASK;
    addr |= SBSDIO_SB_ACCESS_2_4B_FLAG;

    return brcmf_sdiod_skbuff_write(2, addr, &mypkt);
}

static void brcmf_sdio_txfail(void)
{
    uint8_t i, hi, lo;

    /* On failure, abort the command and terminate the frame */
    brcm_log("sdio error, abort command and terminate frame\n");

    brcmf_sdiod_func0_wb(SDIO_CCCR_ABORT, 2, NULL);
    brcmf_sdiod_writeb(SBSDIO_FUNC1_FRAMECTRL, 0x2, NULL);

    for (i = 0; i < 3; i++) {
        hi = brcmf_sdiod_readb(SBSDIO_FUNC1_WFRAMEBCHI, NULL);
        lo = brcmf_sdiod_readb(SBSDIO_FUNC1_WFRAMEBCLO, NULL);
        if ((hi == 0) && (lo == 0))
            break;
    }
    bus->tx_fail_count++;
    if (bus->state == CONNECTED &&
            bus->tx_fail_count >= BRCMF_TX_FAIL_RECOVER_THRESHOLD) {
        brcmf_mark_disconnected("txfail threshold", BRCMF_E_TXFAIL,
                bus->tx_fail_count, 0);
        bus->tx_fail_count = 0;
    }
}

static int brcmf_sdio_tx_ctrlframe(uint8_t *frame, uint16_t len)
{
    uint8_t doff;
    uint16_t pad;
    uint retries = 0;
    struct brcmf_sdio_hdrinfo hd_info = {0};
    int ret;

    /* Back the pointer to make room for bus header */
    frame -= SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN;
    len += SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN;

    /* Add alignment padding (optional for ctl frames) */
    doff = ((unsigned long)frame % ALIGNMENT);
    if (doff) {
        frame -= doff;
        len += doff;
        memset(frame + SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN, 0, doff);
    }

    /* Round send length to next SDIO block */
    pad = 0;
    if (bus->roundup && bus->blocksize && (len > bus->blocksize)) {
        pad = bus->blocksize - (len % bus->blocksize);
        if ((pad > bus->roundup) || (pad >= bus->blocksize))
            pad = 0;
    } else if (len % ALIGNMENT) {
        pad = ALIGNMENT - (len % ALIGNMENT);
    }
    len += pad;

    hd_info.len = len - pad;
    hd_info.channel = SDPCM_CONTROL_CHANNEL;
    hd_info.dat_offset = doff + SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN;
    hd_info.seq_num = bus->tx_seq;
    hd_info.lastfrm = true;
    hd_info.tail_pad = pad;
    brcmf_sdio_hdpack(frame, &hd_info);

    do {
        ret = brcmf_sdiod_send_buf(frame, len);

        if (ret < 0)
            brcmf_sdio_txfail();
        else
            bus->tx_seq = (bus->tx_seq + 1) % SDPCM_SEQ_WRAP;
    } while (ret < 0 && retries++ < TXRETRIES);

    return ret;
}

static int
brcmf_sdio_txpkt_prep(struct sk_buff *pkt, uint chan)
{
    uint8_t txseq;

    struct brcmf_sdio_hdrinfo hd_info = {0};
    skb_push(pkt, 16);
    txseq = bus->tx_seq;
    hd_info.len = pkt->len;
    hd_info.lastfrm = true;
    hd_info.channel = chan;
    hd_info.dat_offset = 12;
    hd_info.seq_num = txseq++;
    ((uint32_t*)pkt->data)[3] = 0x20;
    brcmf_sdio_hdpack(pkt->data, &hd_info);
    return 0;
}

static int brcmf_sdio_intr_rstatus(void)
{
    struct brcmf_core *core = bus->sdio_core;
    uint32_t addr;
    unsigned long val;
    int ret = 0;

    addr = core->base + SD_REG(intstatus);

    val = brcmf_sdiod_readl(addr, &ret);
    if (ret != 0)
        return ret;

    val &= HOSTINTMASK;
    bus->fcstate = !!(val & I_HMB_FC_STATE);

    /* Clear interrupts */
    if (val) {
        brcmf_sdiod_writel(addr, val, &ret);
        bus->intstatus |= val;
    }

    return ret;
}

int brcmf_sdiod_send_pkt(struct sk_buff* pkt)
{
    uint32_t addr = bus->cc_core->base;
    int err;

    //brcm_log("send addr = 0x%x, size = %d\n", addr, pkt->len);

    err = brcmf_sdiod_set_backplane_window(addr);
    if (err)
        return err;

    addr &= SBSDIO_SB_OFT_ADDR_MASK;
    addr |= SBSDIO_SB_ACCESS_2_4B_FLAG;


    return brcmf_sdiod_skbuff_write(2, addr, pkt);
}


static void brcmf_sdio_dpc_ex(bool read_intr)
{
    uint32_t newstatus = 0;
    uint32_t intstat_addr = bus->sdio_core->base + SD_REG(intstatus);
    uint32_t intstatus;
    uint32_t start_usec;
    int err = 0;

    start_usec = brcmf_now_usec();
    brcmf_dpc_enter();
    brcmf_stat.dpc_rounds++;
    /*
     * The func1 intstatus read+write pair is the most expensive single thing
     * a DPC round does: two accesses outside func2, each paying
     * SDHCI_MIN_CMD_GAP_US (250us) of issue-side spacing, i.e. 500us of the
     * pump standing still to ask the firmware what it wants. read_intr is
     * only set when the answer can actually be new, so a plain TX-queue drain
     * now costs no control-plane bus time at all.
     *
     * Reusing bus->intstatus when skipping is not acting on stale data: that
     * field is written back at the end of this function and carries exactly
     * the bits deliberately deferred from the previous round. bus->fcstate
     * likewise only changes on I_HMB_FC_CHANGE, which raises a card
     * interrupt, and BRCMF_DPC_INTR_POLL_MAX_MS bounds how long a missed one
     * could go unnoticed.
     */
    if (read_intr) {
        err = brcmf_sdio_intr_rstatus();
        brcmf_stat.intr_reads++;
        brcmf_stat.last_intr_read_ms = kernel_tic_ms(0);
    } else {
        brcmf_stat.intr_skips++;
    }
    intstatus = bus->intstatus;

    /* Handle flow-control change: read new state in case our ack
     * crossed another change interrupt.  If change still set, assume
     * FC ON for safety, let next loop through do the debounce.
     */
    if (intstatus & I_HMB_FC_CHANGE) {
        intstatus &= ~I_HMB_FC_CHANGE;
        brcmf_sdiod_writel(intstat_addr, I_HMB_FC_CHANGE, &err);

        newstatus = brcmf_sdiod_readl(intstat_addr, &err);

        bus->fcstate = !!(newstatus & (I_HMB_FC_STATE | I_HMB_FC_CHANGE));
        intstatus |= (newstatus & bus->hostintmask);
    }
    /* Handle host mailbox indication */
    if (intstatus & I_HMB_HOST_INT) {
        intstatus &= ~I_HMB_HOST_INT;
        intstatus |= brcmf_sdio_hostmail();
    }
    /* Generally don't ask for these, can get CRC errors... */
    if (intstatus & I_WR_OOSYNC) {
        brcm_log("Dongle reports WR_OOSYNC\n");
        intstatus &= ~I_WR_OOSYNC;
    }
    if (intstatus & I_RD_OOSYNC) {
        brcm_log("Dongle reports RD_OOSYNC\n");
        intstatus &= ~I_RD_OOSYNC;
    }
    if (intstatus & I_SBINT)
        intstatus &= ~I_SBINT;
    /* Would be active due to wake-wlan in gSPI */
    if (intstatus & I_CHIPACTIVE)
        intstatus &= ~I_CHIPACTIVE;
    /* Recover from stuck rxskip — if firmware hasn't sent NAKHANDLED
     * within 200ms, force-clear and let firmware re-signal when ready. */
    if (bus->rxskip) {
        uint32_t skip_elapsed = brcmf_elapsed_usec(bus->rxskip_usec,
                                                    brcmf_now_usec());
        if (skip_elapsed > 200000) {  /* 200ms timeout */
            brcm_log("rxskip stuck for %u us, forcing recovery\n",
                     skip_elapsed);
            bus->rxskip = false;
            bus->cur_read.len = 0;
            /* Keep rxpending true so DPC stays active.
             * Do NOT force I_HMB_FRAME_IND — let firmware
             * re-signal when it has data ready to avoid
             * reading from empty FIFO (CRC error → re-trigger). */
        }
    }
    /* Ignore frame indications if rxskip is set */
    if (bus->rxskip)
        intstatus &= ~I_HMB_FRAME_IND;
    /* Recover from stuck rxpending — no frame indication arrived for too
     * long after rxskip recovery. Force a readframes attempt so the
     * all-zero header clears rxpending, or escalate to disconnect. */
    if (bus->rxpending && !bus->rxskip && bus->rxpending_since_ms) {
        if (!bus->rx_queue_blocked) {
            uint32_t pend_ms = kernel_tic_ms(0) - bus->rxpending_since_ms;

            if (pend_ms > BRCMF_RXPENDING_STUCK_MS) {
                brcm_log("rxpending stuck %u ms, forcing readframes\n", pend_ms);
                intstatus |= I_HMB_FRAME_IND;
                bus->rxpending_since_ms = 0;
            }
        }
    }
    /* On frame indication, read available frames */
    if ((intstatus & I_HMB_FRAME_IND) && (bus->clkstate == CLK_AVAIL)) {
        if (!brcmf_rx_queue_should_pause()) {
            uint rx_budget = brcmf_rx_queue_read_budget(bus->rxbound);

            if (rx_budget > 0)
                brcmf_sdio_readframes(rx_budget);
        }
        if (!bus->rxpending)
            intstatus &= ~I_HMB_FRAME_IND;
    }
    //brcmf_sdio_clrintr(bus);
    bus->intstatus = intstatus;
    //brcmf_sdiod_writel(intstat_addr, intstatus, &err);

    if ((bus->clkstate == CLK_AVAIL) && !bus->fcstate && txctl_ok()) {
        uint8_t *ctrl_buf = NULL;
        uint32_t ctrl_len = 0;
        bool have_ctrl = false;

        pthread_mutex_lock(&brcm_ctrl_mutex);
        if (bus->ctrl_frame_stat) {
            ctrl_buf = bus->ctrl_frame_buf;
            ctrl_len = bus->ctrl_frame_len;
            have_ctrl = true;
        }
        pthread_mutex_unlock(&brcm_ctrl_mutex);

        if (have_ctrl) {
            err = brcmf_sdio_tx_ctrlframe(ctrl_buf, ctrl_len);
            pthread_mutex_lock(&brcm_ctrl_mutex);
            if (bus->ctrl_frame_stat &&
                bus->ctrl_frame_buf == ctrl_buf &&
                bus->ctrl_frame_len == ctrl_len) {
                bus->ctrl_frame_err = err;
                bus->ctrl_frame_stat = false;
            }
            pthread_mutex_unlock(&brcm_ctrl_mutex);
            if (err)
                brcm_log("sdio ctrlframe tx failed err=%d\n", err);
        }
    }
    /* Send queued frames (respect hardware flow control) */
    int max_frames = BRCMF_TX_BATCH_LIMIT;
    int tx_sent = 0;
    bool tx_writable = false;
    /* headroom for skb_push(16) in txpkt_prep, tail pad for the
     * 4-byte round-up in brcmf_sdiod_skbuff_write */
    static uint8_t tx_buf[SDPCM_TX_HEADROOM + MAX_FRAME_SIZE + ALIGNMENT];
    while(bus->state == CONNECTED && !bus->fcstate &&
          queue_buffer_check(bus->tx_queue) && max_frames--){
        if (!txctl_ok())
            break;
        struct sk_buff pkt = {0};
        pkt.mem = tx_buf;
        pkt.total = sizeof(tx_buf);
        pkt.data = tx_buf + SDPCM_TX_HEADROOM;
        ipc_disable();
        int len = queue_buffer_pop(bus->tx_queue, pkt.data, MAX_FRAME_SIZE);
        ipc_enable();
        if (len <= 0)
            break;
        skb_put(&pkt, len);
        brcmf_sdio_txpkt_prep(&pkt, 2);
        int ret = brcmf_sdiod_send_pkt(&pkt);
        if (ret < 0) {
            brcmf_sdio_txfail();
            break;
        }
        bus->tx_fail_count = 0;
        bus->tx_seq++;
        tx_sent++;
        if (brcmf_tx_queue_resume_writes_if_room())
            tx_writable = true;
    }
    if (tx_sent > 0) {
        brcmf_stat.tx_frames += (uint32_t)tx_sent;
        bus->last_tx_success_ms = kernel_tic_ms(0);
        if (tx_writable || !brcmf_tx_queue_should_block_writes())
            brcm_wakeup_dev(VFS_EVT_WR);
    }

    brcm_dpc_last_usec = brcmf_elapsed_usec(start_usec, brcmf_now_usec());
    brcmf_dpc_leave();
}

/*
 * Bring-up, recovery and control-poll contexts: always read intstatus. They
 * are not throughput sensitive and must not act on a deferred view of the
 * firmware's interrupt state. Only the data-path worker loop in
 * brcm_worker_main() skips it, and only under the conditions documented at
 * brcmf_sdio_dpc_ex().
 */
static void brcmf_sdio_dpc(void)
{
    brcmf_sdio_dpc_ex(true);
}

int brcmf_sdio_bus_txctl(unsigned char *msg, uint msglen)
{
    int ret = 0;
    uint32_t start_usec;
    uint32_t attempt = 0;

    /* Send from dpc */
    pthread_mutex_lock(&brcm_ctrl_mutex);
    bus->ctrl_frame_buf = msg;
    bus->ctrl_frame_len = msglen;
    bus->ctrl_frame_stat = true;
    bus->rxlen = 0;
    pthread_mutex_unlock(&brcm_ctrl_mutex);

    start_usec = brcmf_now_usec();
    while (brcmf_elapsed_usec(start_usec, brcmf_now_usec()) < BRCMF_CTL_TX_TIMEOUT_US) {
        bool pending;

        pthread_mutex_lock(&brcm_ctrl_mutex);
        pending = bus->ctrl_frame_stat;
        pthread_mutex_unlock(&brcm_ctrl_mutex);
        if (!pending)
            break;
        if (brcmf_ctl_poll_should_run_dpc(attempt))
            brcmf_sdio_dpc();
        usleep(brcmf_ctl_poll_sleep_usec(attempt));
        attempt++;
    }

    pthread_mutex_lock(&brcm_ctrl_mutex);
    if(bus->ctrl_frame_stat){
        brcm_log("ctrl_frame timeout len=%u\n", msglen);
        bus->ctrl_frame_stat = false;
    }else{
        ret = bus->ctrl_frame_err;
    }
    pthread_mutex_unlock(&brcm_ctrl_mutex);
    return ret;
}

int brcmf_sdio_bus_rxctl(unsigned char *msg, uint msglen)
{
    uint rxlen = 0;
    uint32_t start_usec;
    uint32_t attempt = 0;
    bool got_frame = false;

    /* Wait until control frame is available */
    //timeleft = brcmf_sdio_dcmd_resp_wait(bus, &bus->rxlen, &pending);
    start_usec = brcmf_now_usec();
    while (brcmf_elapsed_usec(start_usec, brcmf_now_usec()) < BRCMF_CTL_RX_TIMEOUT_US) {
        pthread_mutex_lock(&brcm_ctrl_mutex);
        if (bus->rxlen) {
            got_frame = true;
            rxlen = bus->rxlen - bus->rxdoff;
            memcpy(msg, bus->rxctl + bus->rxdoff, min(msglen, rxlen));
            bus->rxlen = 0;
            pthread_mutex_unlock(&brcm_ctrl_mutex);
            break;
        }
        pthread_mutex_unlock(&brcm_ctrl_mutex);
        if (brcmf_ctl_poll_should_run_dpc(attempt))
            brcmf_sdio_dpc();
        usleep(brcmf_ctl_poll_sleep_usec(attempt));
        attempt++;
    }

    if (!got_frame) {
        brcm_log("resumed on timeout\n");
        brcmf_sdio_checkdied();
    } else if (!rxlen) {
        brcm_log("resumed for unknown reason?\n");
        brcmf_sdio_checkdied();
    }

    return rxlen ? (int)rxlen : -ETIMEDOUT;
}



int brcmf_sdiod_probe(void){
    int ret = 0, err = 0;
    bus = malloc(sizeof(struct brcmf_dev));
    if (!bus)
        return -ENOMEM;
    memset(bus, 0, sizeof(struct brcmf_dev));

#if 0
    brcm_dummy_read(0x0, 1);
    brcm_dummy_read(0x8, 1);
    brcm_dummy_read(0x12, 2);
    brcm_dummy_read(0x9, 3);
    brcm_dummy_read(0x10ac, 0xd5);
#endif
    uint8_t val = sdio_readb(0, 0x13, &ret);
    if (ret) {
        brcm_log("Failed %d\n", ret);
    }

    sdio_writeb(0, 0x3, 0x13, &ret);
    if (ret) {
        brcm_log("Failed %d\n", ret);
    }

    val = sdio_readb(0, 0x7, &ret);
    if (ret) {
        brcm_log("Failed %d\n", ret);
    }
    (void)val;

    sdio_writeb(0, 0x42, 0x7, &ret);
    if (ret) {
        brcm_log("Failed %d\n", ret);
    }
#if 0
        brcm_dummy_read(0x100, 1);
        brcm_dummy_read(0x109, 3);
        brcm_dummy_read(0x1000, 0x37);

        brcm_dummy_read(0x200, 1);
        brcm_dummy_read(0x209, 3);
        brcm_dummy_read(0x1038, 0x37);

        brcm_dummy_read(0x300, 1);
        brcm_dummy_read(0x309, 3);
        brcm_dummy_read(0x1070, 0x3c);
#endif
    ret = sdio_set_block_size(1, 64);
    if (ret) {
        brcm_log("Failed to set F1 blocksize\n");
        return ret;
    }

    ret = sdio_set_block_size(2, 512);
    if (ret) {
        brcm_log("Failed to set blocksize\n");
        return ret;
    } 

    ret = sdio_enable_func(1);
    if (ret) {
        brcm_log("Failed to enable F1: err=%d\n", ret);
    } else {
        /*
         * On Pi5 the CCCR ready bits flip before the first func1 command
         * path is reliably usable: runtime logs show the very first
         * CHIPCLKCSR CMD52 write can still fail immediately after func1
         * enable in both HS and legacy timing. Give the dongle a short
         * settle window before touching func1 core registers.
         */
        usleep(20000);
    }

    uint32_t clkctl = 0;
    /*
     * Force PLL off until brcmf_chip_attach()
     * programs PLL control regs
     */

    brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR, BRCMF_INIT_CLKCTL1,
               &err);
    if (!err)
        clkctl = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR,
                       &err);

    if (err || ((clkctl & ~SBSDIO_AVBITS) != BRCMF_INIT_CLKCTL1)) {
        brcm_log("ChipClkCSR access: err %d wrote 0x%02x read 0x%02x\n",
              err, BRCMF_INIT_CLKCTL1, clkctl);
        return err;
    }

    /* Without ALP the backplane is not clocked and every chip-attach
     * CMD53 read stalls for a full transfer timeout; fail the probe
     * fast so the platform-reset retry loop power-cycles the chip. */
    err = brcmf_sdio_buscoreprep();
    if (err) {
        brcm_log("wlan: buscoreprep failed %d, chip clock not ready\n", err);
        return err;
    }
    bus->ci = brcmf_chip_attach();
    bus->sdio_core   = brcmf_chip_get_core(BCMA_CORE_SDIO_DEV);
    bus->cc_core = brcmf_chip_get_core(BCMA_CORE_CHIPCOMMON);
    if (!bus->ci || !bus->sdio_core || !bus->cc_core) {
        brcm_log("wlan: chip attach incomplete ci=%p sdio=%p cc=%p\n",
              bus->ci, bus->sdio_core, bus->cc_core);
        return -ENODEV;
    }
    if (brcmf_sdio_kso_init()) {
        brcm_log("error enabling KSO\n");
        return -1;
    }

    brcmf_sdio_drivestrengthinit(6);

    uint32_t reg_val = brcmf_sdiod_func0_rb(SDIO_CCCR_BRCM_CARDCTRL, &err);
    if (err){
        brcm_log("WLAN backplane reset error\n");
        return err;
    }
    
    reg_val |= SDIO_CCCR_BRCM_CARDCTRL_WLANRESET;

    brcmf_sdiod_func0_wb(SDIO_CCCR_BRCM_CARDCTRL, reg_val, &err);
    if (err){
        brcm_log("WLAN backplane reset error\n");
        return err;
    }

    struct brcmf_core* pmu = brcmf_chip_get_pmu();
    uint32_t reg_addr = CORE_CC_REG(pmu->base, pmucontrol);
    reg_val = brcmf_sdiod_readl(reg_addr, &err);
    if (err){
        brcm_log("PMU reset error\n");
        return err;
    }

    reg_val |= (BCMA_CC_PMU_CTL_RES_RELOAD << BCMA_CC_PMU_CTL_RES_SHIFT);
    brcmf_sdiod_writel(reg_addr, reg_val, &err);
    if (err){
        brcm_log("PMU write error\n");
        return err;
    }
    bus->tx_max = 0;
    bus->tx_seq = 255;
    bus->rxbound = BRCMF_RXBOUND;
    bus->txbound = 20;
    bus->blocksize = bus->roundup = 512;
    bus->head_align = ALIGNMENT;
    bus->sgentry_align = ALIGNMENT;

    bus->rxhdr = malloc(64);
    bus->rxctl = malloc(8192);

    bus->rx_queue = queue_buffer_alloc(BRCMF_RX_QUEUE_SLOTS, MAX_FRAME_SIZE);
    bus->tx_queue = queue_buffer_alloc(BRCMF_TX_QUEUE_SLOTS, MAX_FRAME_SIZE);
    if (!bus->rxhdr || !bus->rxctl || !bus->rx_queue || !bus->tx_queue) {
        brcm_log("wlan: buffer alloc failed rxhdr=%p rxctl=%p rxq=%p txq=%p\n",
              bus->rxhdr, bus->rxctl, bus->rx_queue, bus->tx_queue);
        return -ENOMEM;
    }
    /* Disable F2 to clear any intermediate frame state on the dongle */
    sdio_disable_func(2);

    /* Done with backplane-dependent accesses, can drop clock... */
    brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR, 0, NULL);
    bus->clkstate = CLK_SDONLY;

    ret = sdio_set_block_size(3, 512);
    if (ret) {
        brcm_log("Failed to set F3 blocksize\n");
        return ret;
    }

    uint32_t fw_len;
    uint32_t nvram_len;
    uint8_t *fw = brcmf_fw_get_firmware(&fw_len);
    uint8_t* nvram = brcmf_fw_get_nvram(&nvram_len);
    if (!fw || fw_len == 0) {
        brcm_log("wlan: no firmware mapping for chip %s\n",
              bus->ci ? bus->ci->name : "unknown");
        return -ENODEV;
    }
    if (nvram_len == 0) {
        nvram = brcmf_fw_get_nvram_fallback_only(&nvram_len);
    }
    if (!nvram || nvram_len == 0) {
        return -EINVAL;
    }

    bus->alp_only = true;
    ret = brcmf_sdio_download_firmware(fw, fw_len, nvram, nvram_len);
    bus->alp_only = false;
    if (ret) {
        brcm_log("wlan: fw download failed %d\n", ret);
        return ret;
    }

    /* Make sure backplane clock is on, needed to generate F2 interrupt. */
    if (bus->clkstate != CLK_AVAIL)
        brcmf_sdio_clkctl(CLK_AVAIL, false);
    if (bus->clkstate != CLK_AVAIL){
        brcm_log("clock not available after firmware download\n");
        return -1;
    }

    /* Force clocks on backplane to be sure F2 interrupt propagates */
    uint8_t saveclk = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR, &err);
    if (!err) {
        uint8_t bpreq = saveclk;
        bpreq |= SBSDIO_FORCE_HT;
        brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR,
                   bpreq, &err);
        if (!err) {
            int timeout = 15;

            do {
                saveclk = brcmf_sdiod_readb(SBSDIO_FUNC1_CHIPCLKCSR, &err);
                if (err || (saveclk & (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL)) ==
                           (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL))
                    break;
                usleep(100000);
            } while (timeout-- > 0);

            if (!err &&
                (saveclk & (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL)) !=
                (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL)) {
                err = -ETIME;
            }
        }
    }
    if (err) {
        brcm_log("Failed to force clock for F2: err %d\n", err);
        return err;
    }

    struct sdpcm_shared sh;

    err = brcmf_sdio_wait_fw_ready(&sh);
    if (err) {
        /*
         * Firmware that never publishes its shared area cannot answer
         * any ioctl. Fail the probe instead of limping on: the recovery
         * path power-cycles the chip and retries the download.
         */
        brcm_log("firmware shared info not ready after download: %d\n", err);
        return err;
    }
    if (sh.console_addr)
        brcm_console_init(sh.console_addr);

    /* Enable function 2 (frame transfers) */
    brcmf_sdiod_writel(bus->sdio_core->base + SD_REG(tosbmailboxdata),
               SDPCM_PROT_VERSION << SMB_DATA_VERSION_SHIFT, NULL);


    err = sdio_enable_func(2);

    if (!err) {
        bus->hostintmask = HOSTINTMASK;
        brcmf_sdiod_writel(bus->sdio_core->base + SD_REG(hostintmask),
                   bus->hostintmask, NULL); 

        brcmf_sdiod_writeb(SBSDIO_WATERMARK, DEFAULT_F2_WATERMARK, &err);

        brcmf_chip_sr_capable();
        /* Restore previous clock setting */
        brcmf_sdiod_writeb(SBSDIO_FUNC1_CHIPCLKCSR, saveclk, &err);
    }
    sdio_claim_irq(1);
    sdio_claim_irq(2);

    /*
     * Card-side SDIO_CCCR_IENx is now programmed and the host-side
     * INT_ENABLE.CARD_INT latch is on (sdhci_enable_irq(1) ran from
     * sdio_claim_irq). Route the sdio2 GIC SPI to a user-space handler so
     * the worker can park on proc_block_timeout instead of polling the
     * latch every 10ms. Falls back silently to the polled path if the
     * kernel refuses the INTID or the miss watchdog trips later.
     */
    sdhci_card_irq_arm();

    uint8_t devpend = brcmf_sdiod_func0_rb(SDIO_CCCR_INTx, NULL);
    bus->intstatus = devpend & (INTR_STATUS_FUNC1 |
                               INTR_STATUS_FUNC2);

    return 0;
}

/*
 * Execute a dev-cmd request queued by net_dev_cmd. Runs on the worker
 * thread so firmware dcmd round trips (txctl/rxctl busy-poll waits) are
 * serialised with the DPC/data path instead of racing it from the IPC
 * handler thread. The IPC handler itself returns immediately.
 */
static void brcmf_run_pending_cmd(void)
{
    uint32_t cmd;
    char ssid[sizeof(bus->cmd_ssid)];
    char passwd[sizeof(bus->cmd_passwd)];
    int err;

    if (!bus)
        return;
    if (bus->pending_cmd == BRCMF_CMD_NONE)
        return;

    pthread_mutex_lock(&brcm_ctrl_mutex);
    cmd = bus->pending_cmd;
    bus->pending_cmd = BRCMF_CMD_NONE;
    memcpy(ssid, bus->cmd_ssid, sizeof(ssid));
    memcpy(passwd, bus->cmd_passwd, sizeof(passwd));
    pthread_mutex_unlock(&brcm_ctrl_mutex);

    if (cmd == BRCMF_CMD_SCAN) {
        int prev_state;

        /* State may have moved between enqueue and execution: a
         * housekeeping scan or auto-connect in flight wins, and a still
         * fresh result cache needs no firmware rescan. */
        if (bus->state == SCANNING || bus->state == CONNECTING)
            return;
        if (bus->scan_count > 0 &&
                (kernel_tic_ms(0) - bus->scan_cache_ms) < BRCMF_SCAN_RETRY_TICK)
            return;

        bus->scan_results_ready = false;
        prev_state = bus->state;
        /* Only a non-connected session moves through SCANNING; while
         * CONNECTED the scan is informational and SCAN_COMPLETE restores
         * mpc via the state != SCANNING path. */
        if (prev_state != CONNECTED) {
            memset(bus->ssid, 0, sizeof(bus->ssid));
            bus->state = SCANNING;
            bus->state_since_ms = kernel_tic_ms(0);
        }
        brcmf_scan_set_mpc(false);
        err = scan();
        bus->pending_cmd_err = err;
        if (err) {
            brcmf_scan_set_mpc(true);
            bus->state = prev_state;
        }
        return;
    }

    if (cmd == BRCMF_CMD_CONNECT) {
        char pmkstr[65];
        unsigned char pmk[32];
        const char *pmk_hex;
        size_t ssid_len = strlen(ssid);
        size_t passwd_len = strlen(passwd);

        if (ssid_len == 0 || ssid_len >= sizeof(bus->ssid))
            return;

        if (passwd_len == 64 && brcmf_is_hex_string(passwd, passwd_len)) {
            pmk_hex = passwd;
        } else {
            if (passwd_len < 8 || passwd_len > 63)
                return;
            /* PBKDF2 is CPU-heavy but bounded; acceptable here because a
             * connect is user-initiated and the worker keeps draining RX
             * via the dpc calls inside each dcmd wait. */
            PKCS5_PBKDF2_HMAC((const unsigned char *)passwd, passwd_len,
                    (const unsigned char *)ssid, ssid_len, 4096, 32, pmk);
            to_str(pmkstr, pmk, 32);
            pmk_hex = pmkstr;
        }

        /* Remember the manual choice as the preferred network: scan_result()
         * and the auto-connect path use this when the ssid is not present in
         * the config file, so a failed attempt retries the user's AP instead
         * of reverting to the configured default. */
        snprintf(brcm_manual_ssid, sizeof(brcm_manual_ssid), "%s", ssid);
        snprintf(brcm_manual_pmk, sizeof(brcm_manual_pmk), "%s", pmk_hex);
        snprintf(brcm_manual_passwd, sizeof(brcm_manual_passwd), "%s", passwd);

        /* Preempt whatever the worker was doing (background scan or a
         * stale join); the in-flight firmware escan completes
         * asynchronously and its SCAN_COMPLETE takes the
         * state != SCANNING path. */
        brcmf_scan_set_mpc(true);
        brcmf_scan_cache_clear();
        bus->scan_results_ready = false;
        bus->manual_connect_until_ms = kernel_tic_ms(0) + BRCMF_MANUAL_CONNECT_GUARD_MS;
        memset(bus->ssid, 0, sizeof(bus->ssid));
        memcpy(bus->ssid, ssid, min_t(size_t, ssid_len, sizeof(bus->ssid) - 1));
        /* switching from a live link: connect() issues DISASSOC and the
           firmware answers with deauth/link-down events for our own
           teardown; suppress them so the join of the new AP is not
           mistaken for a link loss (see brcmf_note_self_disassoc) */
        if (bus->state == CONNECTED)
            brcmf_note_self_disassoc();
        bus->state = CONNECTING;
        bus->state_since_ms = kernel_tic_ms(0);
        bus->last_error = 0;
        bus->last_event_type = 0;
        bus->last_event_status = 0;
        bus->last_event_reason = 0;
        snprintf(bus->last_reason, sizeof(bus->last_reason), "%s", "connecting");
        err = connect(bus->ssid, pmk_hex);
        bus->pending_cmd_err = err;
        if (err) {
            bus->state = DISCONNECTED;
            bus->state_since_ms = kernel_tic_ms(0);
            bus->last_error = err;
            snprintf(bus->last_reason, sizeof(bus->last_reason), "%s", "connect command failed");
            /* Release the manual-connect guard and the target ssid right
             * away: a failed attempt must not leave the background
             * scan/auto-connect suppressed for the full guard window,
             * which reads as "connect gave no result and nothing moves". */
            bus->manual_connect_until_ms = 0;
            memset(bus->ssid, 0, sizeof(bus->ssid));
        }
        return;
    }
}


static void* brcm_worker_main(void* p) {
    (void)p;
    uint32_t next_housekeeping_ms = 0;
    uint32_t next_scan_ms = 0;
    uint32_t sleep_us = BRCMF_WORKER_BUSY_SLEEP_US;
    uint32_t spin_loops = 0;
    uint32_t last_frames = 0;
    int err = -1;
    int attempt;

    /*
     * Bring-up retry loop: the BCM43455 firmware occasionally does not
     * come out of reset after download (no DEVREADY / dead command
     * path). Instead of dying permanently, retry the full probe (which
     * re-downloads the firmware) after a complete platform reset.
     */
    for (attempt = 1; attempt <= BRCMF_MAX_INIT_ATTEMPTS; attempt++) {
        brcm_init_phase_mark(1); /* probe */
        err = brcmf_sdiod_probe();
        if (!err)
            break;
        brcm_log("wlan: probe failed %d (attempt %d/%d)\n",
                err, attempt, BRCMF_MAX_INIT_ATTEMPTS);
        brcmf_probe_cleanup();
        if (attempt < BRCMF_MAX_INIT_ATTEMPTS)
            brcm_platform_reset();
    }
    if (err) {
        brcmf_set_init_failed(err);
        brcm_worker_exited = true;
        return NULL;
    }

    for(int i = 0; i < 500; i++){
        brcmf_sdio_dpc();
        usleep(1000);
    }

    brcm_init_phase_mark(2); /* preinit */

    err = brcmf_c_preinit_dcmds();
    if (err) {
        brcm_log("wlan: preinit failed %d\n", err);
        brcmf_teardown_for_restart();
        brcm_worker_exited = true;
        return NULL;
    }

    brcm_init_phase_mark(0); /* running */
    while(1){
        bool busy = brcmf_worker_has_work();
        /*
         * Ask the free question first. The host controller already latches
         * the card's DAT1 assertion, so sdhci_card_irq_pending() answers "did
         * the card ring?" with one MMIO read instead of a func0 CMD52 and its
         * 250us issue gap. The func0 probe is still reached whenever the
         * latch is quiet and nothing else is pending, so a card that does not
         * drive DAT1 keeps exactly the behaviour it has today.
         */
        bool card_irq = sdhci_card_irq_pending();
        bool func0_irq = false;
        /*
         * Flow-control recovery deadline.
         *
         * While bus->fcstate is latched, hardware flow control gates EVERY TX
         * path: the DPC send loop, brcmf_tx_queue_should_block_writes() ->
         * brcm_send(), and brcmf_worker_has_work() all report "no work", so
         * busy is false and run_dpc collapses to card_irq || func0_irq. But
         * fcstate is cleared ONLY by an intstatus read inside a DPC, and the
         * BRCMF_DPC_INTR_POLL_MAX_MS re-read below is nested inside
         * if(run_dpc) -- so it never fires in exactly this state. The
         * FC-release edge (I_HMB_FC_CHANGE) is precisely the interrupt that
         * can be missed while CARD_INT is masked between the handler and the
         * next park, and a single lost one then wedged TX forever: sshd froze
         * after the few-KB burst that first triggered flow control and only
         * resumed when inbound traffic (a keystroke) rang the card IRQ. Every
         * other stall here has a time-based watchdog (rxskip 200ms, the credit
         * 500ms breakthrough, fw-liveness); fcstate was the only one without.
         * Force a periodic intstatus re-read while flow-controlled so recovery
         * is bounded to one idle slice. The ~500us control read is paid only
         * during an active FC pause, never on the healthy idle path, and the
         * ramp-to-10ms park below is unaffected (progress/pending_io stay
         * false), so this cannot busy-spin.
         */
        bool fc_poll_due = bus->fcstate &&
                (kernel_tic_ms(0) - brcmf_stat.last_intr_read_ms) >=
                BRCMF_DPC_INTR_POLL_MAX_MS;
        bool run_dpc = busy || card_irq || fc_poll_due;

        if (card_irq)
            brcmf_stat.cardirq_hits++;
        /*
         * The func0 CMD52 read of SDIO_CCCR_INTx is the ONLY thing that makes
         * the card release DAT1 -- the func1 DPC reads the backplane intstatus
         * and does not clear the SDIO in-band interrupt. So it must run
         * whenever the latch is hot, not only on the quiet probe. Gating it
         * behind !run_dpc left DAT1 asserted forever once the card rang:
         * CARD_INT re-latched every iteration, card_irq stayed true, func0 was
         * skipped again, and sdhci_card_irq_wait()'s quiet-gate declined every
         * park -- the worker spun (bounded to ~100Hz only by the decline-path
         * usleep) and never actually parked on the IRQ.
         */
        if (card_irq || !run_dpc) {
            func0_irq = brcmf_worker_irq_pending();
            run_dpc = run_dpc || func0_irq;
        }

        if (run_dpc) {
            /*
             * Only pay the func1 intstatus read+write pair when the answer
             * can be new: the card rang, readframes still expects more data,
             * or BRCMF_DPC_INTR_POLL_MAX_MS has elapsed since the last read.
             * That last condition is the safety net -- it bounds how long a
             * card interrupt we failed to observe (DAT1 not latched, or the
             * func0 probe short-circuited by a permanently busy TX queue) can
             * delay an I_HMB_FRAME_IND or I_HMB_FC_CHANGE, so the worst case
             * is a few milliseconds of added latency rather than a wedged
             * bus.
             */
            bool read_intr = card_irq || func0_irq || bus->rxpending || fc_poll_due;

            if (!read_intr &&
                    (kernel_tic_ms(0) - brcmf_stat.last_intr_read_ms) >=
                    BRCMF_DPC_INTR_POLL_MAX_MS)
                read_intr = true;
            brcmf_sdio_dpc_ex(read_intr);
        }

        if (run_dpc && brcmf_diag_last_dpc_usec() >= BRCMF_DPC_SLOW_USEC)
            usleep(BRCMF_WORKER_POST_SLOW_DPC_YIELD_US);

        /* Drain queued dev-cmd requests (scan/connect) here, never in the
         * IPC handler — see brcmf_run_pending_cmd(). */
        brcmf_run_pending_cmd();

        /* mpc restore requested from event/DPC context: the dcmd is only
           safe to issue from the worker's own context */
        if (bus->mpc_restore_pending) {
            bus->mpc_restore_pending = false;
            brcmf_scan_set_mpc(true);
        }

        /*
         * Housekeeping runs on the kernel wall clock, not on accumulated
         * usleep requests. usleep() is quantised to scheduler ticks and the
         * sleep_us=0/short-yield fast path can run thousands of iterations
         * per millisecond, so a locally accumulated tick stalls far behind
         * real time (and stops entirely on the zero-sleep path). That wedged
         * the scan/connect state machine: timeouts and scan retries gated on
         * it never fired, leaving the worker spinning in DPC forever while
         * DHCP never came up. kernel_tic_ms() also shares the clock domain
         * with manual_connect_until_ms set by brcm_connect_ap().
         */
        uint32_t now_ms = kernel_tic_ms(0);
        if (now_ms >= next_housekeeping_ms) {
            next_housekeeping_ms = now_ms + 1000;
            /*
             * On raspix, periodic console polling adds extra F1/backplane
             * traffic while normal F2 RX/TX is active. The regression is
             * consistently triggered by external inbound traffic, so keep
             * console reads out of the connected fast path.
             */
            if (bus->state != CONNECTED &&
                bus->state != SCANNING &&
                bus->state != CONNECTING)
                brcmf_sdio_readconsole();

            /*
             * Firmware liveness watchdog (CONNECTED). BRCMF_FW_LIVENESS_MS
             * was defined for this but never wired up: if the dongle dies
             * silently (e.g. firmware crash under broadcast-storm load
             * without delivering HMB_DATA_FWHALT), the driver would sit in
             * a dead "connected" state forever. Healthy links keep
             * last_rx_success_ms fresh via background traffic, so require
             * both a full liveness window without any successful frame
             * read AND accumulated SDIO rx errors before declaring the
             * firmware dead and resetting the link.
             */
            if (bus->state == CONNECTED) {
                uint32_t now_ms = kernel_tic_ms(0);
                bool rx_silent = (now_ms - bus->last_rx_success_ms) > BRCMF_FW_LIVENESS_MS;
                bool errs_seen = (bus->rx_fail_count > 0);
                /* "clean" firmware stall suspicion: the SDIO bus answers
                   fine and no read errors surface, but the dongle stops
                   delivering frames entirely. TX-with-zero-RX across a
                   doubled window is only suspicion though: a quiet link
                   with purely outbound traffic (keepalives, ARP) looks
                   identical, and resetting on suspicion flap-loops a
                   healthy idle link -- the scan+rejoin churn is itself a
                   permanent wland CPU burn. Prove it with a dcmd instead:
                   a live firmware answers GET_RSSI, a wedged one times
                   out. */
                bool clean_stall_suspect =
                    (now_ms - bus->last_rx_success_ms) > 2 * BRCMF_FW_LIVENESS_MS &&
                    (now_ms - bus->last_tx_success_ms) < BRCMF_FW_LIVENESS_MS;
                if (rx_silent && errs_seen) {
                    brcm_log("fw liveness: no rx for %u ms (rx_fails=%u), resetting link\n",
                            now_ms - bus->last_rx_success_ms,
                            bus->rx_fail_count);
                    brcmf_sdio_checkdied();
                    brcmf_mark_disconnected("fw liveness timeout",
                            0, bus->rx_fail_count, 0);
                } else if (clean_stall_suspect) {
                    uint32_t rssi = 0;
                    if (brcmf_fil_cmd_int_get(0, BRCMF_C_GET_RSSI, &rssi) != 0) {
                        brcm_log("fw liveness: probe dcmd failed after %u ms rx silence, resetting link\n",
                                now_ms - bus->last_rx_success_ms);
                        brcmf_sdio_checkdied();
                        brcmf_mark_disconnected("fw liveness probe failed",
                                0, bus->rx_fail_count, 0);
                    } else {
                        /* firmware answered: proven alive; reopen the
                           suspect window for a full liveness span, so a
                           healthy quiet link is probed at most once per
                           minute */
                        bus->last_rx_success_ms = now_ms;
                    }
                }
            }

            if (bus->state == SCANNING &&
                    (now_ms - bus->state_since_ms) > BRCMF_SCAN_TIMEOUT_MS) {
                brcmf_mark_disconnected("scan timeout", BRCMF_E_SCAN_COMPLETE, 0, 0);
            } else if (bus->state == CONNECTING &&
                    (now_ms - bus->state_since_ms) > BRCMF_CONNECT_TIMEOUT_MS) {
                brcmf_mark_disconnected("connect timeout", BRCMF_E_SET_SSID, 0, 0);
            }

            /*
             * Wedged-firmware watchdog: a firmware stuck in a failing
             * recovery loop (mpc/escan dcmds erroring, deauth/link resets
             * every scan cycle) never trips the consecutive scan-failure
             * streak because its command errors are intermittent. Count
             * link resets without a successful join instead, and force
             * the same full chip restart once the streak grows.
             */
            if (bus->recovery_streak >= BRCMF_RECOVERY_RESTART_STREAK) {
                brcm_log("wlan: %u link resets without a successful join, restarting chip\n",
                        (unsigned)bus->recovery_streak);
                brcmf_teardown_for_restart();
                brcm_worker_exited = true;
                return NULL;
            }

            if (now_ms >= next_scan_ms && bus->state != CONNECTED) {
                if (brcmf_manual_connect_guard_active(now_ms)) {
                    next_scan_ms = now_ms + BRCMF_SCAN_RETRY_TICK;
                    goto worker_done;
                }
                next_scan_ms = now_ms + BRCMF_SCAN_RETRY_TICK;
                brcmf_scan_cache_clear();
                memset(bus->ssid, 0, sizeof(bus->ssid));
                bus->scan_results_ready = false;
                bus->state = SCANNING;
                bus->state_since_ms = kernel_tic_ms(0);
                int scan_err = scan();
                if (scan_err) {
                    /*
                     * Consecutive scan-command failures mean the firmware
                     * command path is dead (firmware crash / card fell off
                     * the bus). Normal link trouble surfaces as events,
                     * not command errors. Tear everything down and let the
                     * lifecycle thread restart the whole stack.
                     */
                    bus->scan_cmd_fail_streak++;
                    if (bus->scan_cmd_fail_streak >= BRCMF_FW_DEAD_SCAN_STREAK) {
                        brcm_log("wlan: %u consecutive scan cmd failures, restarting chip\n",
                                (unsigned)bus->scan_cmd_fail_streak);
                        brcmf_teardown_for_restart();
                        brcm_worker_exited = true;
                        return NULL;
                    }
                } else {
                    bus->scan_cmd_fail_streak = 0;
                }
            }

            if (bus->state == SCANNING && strlen(bus->ssid) == 0 && bus->scan_results_ready) {
                bus->scan_results_ready = false;
                scan_poll_results();
                if (strlen(bus->ssid) == 0) {
                    brcmf_scan_set_mpc(true);
                    bus->state = DISCONNECTED;
                    bus->state_since_ms = kernel_tic_ms(0);
                }
            }

            if(bus->state == SCANNING && strlen(bus->ssid) > 0){
                int idx = config_match_ssid(bus->ssid);
                char*  pmk = (char*)config_get_pmk(idx);
                if(!pmk && idx < 0 && brcm_manual_ssid[0] != '\0' &&
                        strcmp(bus->ssid, brcm_manual_ssid) == 0)
                    pmk = brcm_manual_pmk;
                if(!pmk){

                    const char* passwd = config_get_passwd(idx);
                    if(passwd){
                        char pmkstr[65];
                        unsigned char pmk[32];
                        PKCS5_PBKDF2_HMAC((const unsigned char*)passwd, strlen(passwd), (const unsigned char*)bus->ssid, strlen(bus->ssid), 4096, 32, pmk);
                        to_str(pmkstr, pmk, 32);
                        brcmf_scan_set_mpc(true);
                        bus->state = CONNECTING;
                        bus->state_since_ms = kernel_tic_ms(0);
                        connect(bus->ssid, pmkstr);
                    }else{
                        brcm_log("no passwd fond for ssid: %s\n", config_get_ssid(idx));
                    }
                }else{
                    brcmf_scan_set_mpc(true);
                    bus->state = CONNECTING;
                    bus->state_since_ms = kernel_tic_ms(0);
                    connect(bus->ssid, pmk);
                }
            }
        }

worker_done:
        brcmf_maybe_kick_reader();

        /*
         * Cadence is earned by frames actually moved, not by having run
         * the DPC. run_dpc used to reset the idle ramp to the 400us busy
         * tier on its own, so any spurious card-irq latch, func0 probe
         * hit or stray broadcast frame pinned the worker at busy cadence
         * for as long as the noise continued -- and every busy iteration
         * pays SDIO command gaps as pure busy-spin, which is what burned
         * the CPU at idle. A lone broadcast is still drained by the DPC
         * it triggered, it just no longer collapses the ramp; a real
         * burst re-earns the zero-sleep/busy tiers on the very next
         * iteration, so throughput is unaffected.
         */
        uint32_t frames_now = brcmf_stat.rx_frames + brcmf_stat.tx_frames;
        bool progress = (frames_now != last_frames);
        bool pending_io = brcmf_worker_has_pending_io();
        last_frames = frames_now;

        if (pending_io && progress) {
            /* Burst drain, unchanged: loop immediately while frames move.
             * Still bounded: 64 working loops force one short yield. */
            sleep_us = 0;
            spin_loops++;
            if (spin_loops >= BRCMF_WORKER_SPIN_FALLBACK_LOOPS) {
                sleep_us = BRCMF_WORKER_SPIN_FALLBACK_SLEEP_US;
                spin_loops = 0;
            }
        } else if (pending_io) {
            sleep_us = BRCMF_WORKER_STALL_SLEEP_US;
            spin_loops = 0;
        } else if (progress || brcmf_worker_has_work()) {
            sleep_us = BRCMF_WORKER_BUSY_SLEEP_US;
            spin_loops = 0;
        } else {
            uint32_t idle_cap = brcmf_worker_idle_cap_usec();

            sleep_us = min(sleep_us + BRCMF_WORKER_IDLE_STEP_US, idle_cap);
            spin_loops = 0;
        }

        /*
         * Idle-ramp sleep. When the sdio2 CARD_INT IRQ is armed, park on
         * the kernel delivery token instead of a plain usleep: the handler
         * fires proc_wakeup_by() the moment DAT1 asserts, so first-packet
         * latency drops from up to sleep_us (10ms connected / 20ms
         * disconnected) to interrupt-delivery latency, and the func0 CMD52
         * probe that used to run on every idle tick to catch a missed edge
         * becomes redundant for the common case.
         *
         * The wait slice is capped at SDHCI_CARD_IRQ_WAIT_SLICE_US (10ms)
         * even when sleep_us has ramped past it, so the housekeeping
         * cadence in this loop (rxskip/rxpending watchdogs, next_console,
         * next_housekeeping_ms, brcmf_run_pending_cmd polling) still ticks
         * at ~100Hz worst case -- same as today. sdhci_card_irq_wait()
         * rearms SIGNAL_ENABLE at the start of every park (the handler
         * masks it to break the DAT1-low re-latch), and its miss watchdog
         * permanently falls back to usleep if the SPI path is broken.
         */
        if (sleep_us > 0 && sdhci_card_irq_is_on()) {
            uint32_t slice = sleep_us;
            if (slice > SDHCI_CARD_IRQ_WAIT_SLICE_US)
                slice = SDHCI_CARD_IRQ_WAIT_SLICE_US;
            (void)sdhci_card_irq_wait(slice);
        } else {
            usleep(sleep_us);
        }
    }
}

int brcm_state(void){
    if (bus == NULL)
        return 0;
    if (bus->init_failed)
        return bus->init_error;
    return bus->state;
}

int brcm_scan_trigger(void)
{
    if (!bus)
        return -ENODEV;
    if (bus->init_failed)
        return bus->init_error;
    if (brcm_init_phase != 0)
        return -EBUSY;

    /*
     * Non-blocking by contract: this runs in the vdevice IPC handler,
     * which shares a single kernel IPC task slot across all clients.
     * The firmware escan dcmd is queued for the worker thread
     * (brcmf_run_pending_cmd) instead of being issued here.
     *
     * Rate-limit by cache freshness: while a recent scan result cache
     * exists the caller only wants the list, and returning success
     * without touching the firmware keeps mpc on and the worker idle.
     * The cache is never cleared for UI-triggered scans — entries get
     * replaced naturally by new scan events.
     */
    if (bus->state == SCANNING || bus->state == CONNECTING)
        return -EBUSY;

    if (bus->scan_count > 0 &&
            (kernel_tic_ms(0) - bus->scan_cache_ms) < BRCMF_SCAN_RETRY_TICK)
        return 0;

    pthread_mutex_lock(&brcm_ctrl_mutex);
    /* A queued connect takes precedence over a scan request. */
    if (bus->pending_cmd != BRCMF_CMD_CONNECT) {
        bus->pending_cmd = BRCMF_CMD_SCAN;
        memset(bus->cmd_ssid, 0, sizeof(bus->cmd_ssid));
        memset(bus->cmd_passwd, 0, sizeof(bus->cmd_passwd));
    }
    pthread_mutex_unlock(&brcm_ctrl_mutex);
    return 0;
}

int brcm_connect_ap(const char *ssid, const char *passwd)
{
    size_t ssid_len;
    size_t passwd_len;

    if (!bus)
        return -ENODEV;
    if (bus->init_failed)
        return bus->init_error;
    if (brcm_init_phase != 0)
        return -EBUSY;
    if (!ssid || !passwd)
        return -EINVAL;

    ssid_len = strlen(ssid);
    passwd_len = strlen(passwd);
    if (ssid_len == 0 || ssid_len >= sizeof(bus->ssid))
        return -EINVAL;
    if (passwd_len == 0 || passwd_len >= sizeof(bus->cmd_passwd))
        return -EINVAL;
    if (passwd_len == 64) {
        if (!brcmf_is_hex_string(passwd, passwd_len))
            return -EINVAL;
    } else if (passwd_len < 8 || passwd_len > 63) {
        return -EINVAL;
    }

    /*
     * Non-blocking by contract: the join sequence is ~10 firmware dcmd
     * round trips, each a busy-poll SDIO wait of up to a second. Running
     * that here (vdevice IPC handler, single shared kernel IPC slot)
     * froze every other client of wland and raced the worker's DPC for
     * the SDIO bus — CPU pinned at 100% and the connect itself corrupted.
     * Queue the request; the worker executes it via brcmf_run_pending_cmd
     * and the caller polls "state" for progress.
     */
    pthread_mutex_lock(&brcm_ctrl_mutex);
    bus->pending_cmd = BRCMF_CMD_CONNECT;
    memset(bus->cmd_ssid, 0, sizeof(bus->cmd_ssid));
    memcpy(bus->cmd_ssid, ssid, min_t(size_t, ssid_len, sizeof(bus->cmd_ssid) - 1));
    memset(bus->cmd_passwd, 0, sizeof(bus->cmd_passwd));
    memcpy(bus->cmd_passwd, passwd, min_t(size_t, passwd_len, sizeof(bus->cmd_passwd) - 1));
    pthread_mutex_unlock(&brcm_ctrl_mutex);
    return 0;
}

char* brcm_state_info(void)
{
    json_var_t *json_var;
    char *ret;
    int init_error = 0;
    int last_error = 0;
    int rssi = 0;
    uint32_t last_event_type = 0;
    uint32_t last_event_status = 0;
    uint32_t last_event_reason = 0;
    uint32_t recovery_count = 0;
    bool init_failed = false;
    bool ip_ready = false;
    bool mac_ready = false;
    bool bssid_ready = false;
    bool rssi_ready = false;
    bool scan_results_ready = false;
    enum WL_STATE state = IDLE;
    uint8_t mac[6] = {0};
    char ssid[sizeof(bus->ssid)];
    char last_reason[sizeof(bus->last_reason)];
    char mac_str[18];
    char bssid[18];
    char ip[16];
    char type[16];
    char auth[32];
    char cipher[24];
    uint8_t channel = 0;
    uint32_t scan_idx = 0;

    json_var = json_var_new_obj(NULL, NULL);
    if (!json_var)
        return NULL;

    memset(ssid, 0, sizeof(ssid));
    memset(last_reason, 0, sizeof(last_reason));
    memset(mac_str, 0, sizeof(mac_str));
    memset(bssid, 0, sizeof(bssid));
    memset(ip, 0, sizeof(ip));
    memset(type, 0, sizeof(type));
    memset(auth, 0, sizeof(auth));
    memset(cipher, 0, sizeof(cipher));
    if (!bus) {
        json_var_add(json_var, "state", json_var_new_str("not_ready"));
        json_var_add(json_var, "ok", json_var_new_bool(false));
        json_var_add(json_var, "error", json_var_new_int(-ENODEV));
        json_var_add(json_var, "reason", json_var_new_str("device not ready"));
        json_var_add(json_var, "ssid", json_var_new_str(""));
        json_var_add(json_var, "mac", json_var_new_str(""));
        json_var_add(json_var, "bssid", json_var_new_str(""));
        json_var_add(json_var, "rssi", json_var_new_int(0));
        json_var_add(json_var, "rssi_ready", json_var_new_bool(false));
        json_var_add(json_var, "ip", json_var_new_str(""));
        json_var_add(json_var, "ip_ready", json_var_new_bool(false));
        ret = json_var_to_cstr(json_var);
        json_var_unref(json_var);
        return ret;
    }

    pthread_mutex_lock(&brcm_ctrl_mutex);
    state = bus->state;
    init_failed = bus->init_failed;
    init_error = bus->init_error;
    last_error = bus->last_error;
    last_event_type = bus->last_event_type;
    last_event_status = bus->last_event_status;
    last_event_reason = bus->last_event_reason;
    recovery_count = bus->recovery_count;
    scan_results_ready = bus->scan_results_ready;
    memcpy(ssid, bus->ssid, sizeof(ssid));
    memcpy(last_reason, bus->last_reason, sizeof(last_reason));
    if (brcmf_find_best_scan_cache_locked(ssid, &scan_idx)) {
        brcmf_format_hwaddr(bus->scan_cache[scan_idx].bssid, bssid, sizeof(bssid));
        rssi = (int)bus->scan_cache[scan_idx].rssi;
        rssi_ready = true;
        bssid_ready = (bssid[0] != '\0');
        channel = bus->scan_cache[scan_idx].channel;
        snprintf(type, sizeof(type), "%s", bus->scan_cache[scan_idx].type);
        snprintf(auth, sizeof(auth), "%s", bus->scan_cache[scan_idx].auth);
        snprintf(cipher, sizeof(cipher), "%s", bus->scan_cache[scan_idx].cipher);
    }
    pthread_mutex_unlock(&brcm_ctrl_mutex);

    if (brcm_mac_ready()) {
        get_ethaddr((char *)mac);
        brcmf_format_hwaddr(mac, mac_str, sizeof(mac_str));
        mac_ready = (mac_str[0] != '\0');
    }

    json_var_add(json_var, "state", json_var_new_str(brcmf_state_name(state)));
    json_var_add(json_var, "ok", json_var_new_bool(!init_failed && last_error == 0));
    json_var_add(json_var, "init_failed", json_var_new_bool(init_failed));
    json_var_add(json_var, "init_error", json_var_new_int(init_error));
    json_var_add(json_var, "error", json_var_new_int(last_error));
    json_var_add(json_var, "scan_ready", json_var_new_bool(scan_results_ready));
    json_var_add(json_var, "recovery_count", json_var_new_int((int)recovery_count));
    json_var_add(json_var, "ssid", json_var_new_str(ssid));
    json_var_add(json_var, "mac", json_var_new_str(mac_str));
    json_var_add(json_var, "mac_ready", json_var_new_bool(mac_ready));
    json_var_add(json_var, "bssid", json_var_new_str(bssid));
    json_var_add(json_var, "bssid_ready", json_var_new_bool(bssid_ready));
    json_var_add(json_var, "rssi", json_var_new_int(rssi));
    json_var_add(json_var, "rssi_ready", json_var_new_bool(rssi_ready));
    json_var_add(json_var, "channel", json_var_new_int((int)channel));
    json_var_add(json_var, "type", json_var_new_str(type));
    json_var_add(json_var, "auth", json_var_new_str(auth));
    json_var_add(json_var, "cipher", json_var_new_str(cipher));
    json_var_add(json_var, "ip", json_var_new_str(ip));
    json_var_add(json_var, "ip_ready", json_var_new_bool(ip_ready));
    json_var_add(json_var, "reason", json_var_new_str(last_reason[0] ? last_reason : "none"));
    json_var_add(json_var, "event_type", json_var_new_int((int)last_event_type));
    json_var_add(json_var, "event_status", json_var_new_int((int)last_event_status));
    json_var_add(json_var, "event_reason", json_var_new_int((int)last_event_reason));
    /*
     * SDIO pump accounting. Sample twice around a transfer and divide the
     * deltas by the elapsed seconds to see the real cost structure:
     * intr_reads x 500us is control-plane bus time, func0_probes x 250us more,
     * and rx_frames + tx_frames is what that time actually bought.
     * rd_wakeups should now track rx_frames only at burst starts, not 1:1.
     */
    json_var_add(json_var, "dpc_rounds", json_var_new_int((int)brcmf_stat.dpc_rounds));
    json_var_add(json_var, "dpc_intr_reads", json_var_new_int((int)brcmf_stat.intr_reads));
    json_var_add(json_var, "dpc_intr_skips", json_var_new_int((int)brcmf_stat.intr_skips));
    json_var_add(json_var, "dpc_cardirq_hits", json_var_new_int((int)brcmf_stat.cardirq_hits));
    json_var_add(json_var, "dpc_func0_probes", json_var_new_int((int)brcmf_stat.func0_probes));
    json_var_add(json_var, "dpc_last_usec", json_var_new_int((int)brcmf_diag_last_dpc_usec()));
    json_var_add(json_var, "rx_frames", json_var_new_int((int)brcmf_stat.rx_frames));
    json_var_add(json_var, "tx_frames", json_var_new_int((int)brcmf_stat.tx_frames));
    json_var_add(json_var, "rd_wakeups", json_var_new_int((int)brcmf_stat.rd_wakeups));
    json_var_add(json_var, "rx_queue_depth", json_var_new_int(brcm_check_data()));
    json_var_add(json_var, "rx_queue_drops", json_var_new_int((int)bus->rx_queue_drops));
    json_var_add(json_var, "tx_queue_drops", json_var_new_int((int)bus->tx_queue_drops));
    /*
     * Hardware flow-control / TX-credit window. fcstate=1 means the firmware
     * has paused host TX (I_HMB_FC_STATE); tx_seq/tx_max is the SDPCM credit
     * window (tx_max - tx_seq frames may still be written). During a TX stall
     * these separate a flow-control wedge (fcstate stuck at 1) from credit
     * starvation (fcstate 0 with tx_max == tx_seq).
     */
    json_var_add(json_var, "fcstate", json_var_new_int(bus->fcstate ? 1 : 0));
    json_var_add(json_var, "tx_seq", json_var_new_int((int)bus->tx_seq));
    json_var_add(json_var, "tx_max", json_var_new_int((int)bus->tx_max));
    ret = json_var_to_cstr(json_var);
    json_var_unref(json_var);
    return ret;
}

char* brcm_scan_list(void)
{
    char *ret = brcmf_format_scan_results();
    if (bus && bus->scan_results_ready && bus->state != SCANNING)
        brcmf_scan_set_mpc(true);
    return ret;
}

/*
 * Lifecycle watchdog: the worker thread can exit on its own (bring-up
 * failed after retries, firmware died at runtime) or wedge inside init
 * (firmware never leaves reset while the worker sits in a probe/preinit
 * wait loop). In either case power-cycle the chip and restart the worker
 * instead of leaving the wlan device dead forever.
 */
static void *brcm_lifecycle_thread(void *p)
{
    (void)p;
    uint32_t restart_rounds = 0;
    uint32_t connected_since_ms = 0;

    while (1) {
        usleep(1000000);

        uint32_t now = kernel_tic_ms(0);
        int phase = brcm_init_phase;
        if (phase != 0) {
            uint32_t limit = (phase == 1) ? BRCMF_INIT_PROBE_TIMEOUT_MS
                                          : BRCMF_INIT_PREINIT_TIMEOUT_MS;
            if ((now - brcm_init_phase_ms) > limit) {
                /* Worker stuck inside init: yank the chip out from under
                 * it so the in-flight SDIO ops fail and the probe aborts. */
                brcm_log("wlan: init phase %d stuck >%ums, power-cycling chip\n",
                        phase, (unsigned)limit);
                brcm_init_phase_ms = now;
                brcmf_wlan_reg_on(false);
                usleep(20000);
                brcmf_wlan_reg_on(true);
                usleep(300000);
            }
            continue;
        }

        if (!brcm_worker_exited) {
            /* a stable link proves the last recovery worked: reset the
               restart counter so transient storms spread across uptime
               never accumulate into a permanent give-up */
            if (brcm_state() == CONNECTED) {
                if (connected_since_ms == 0)
                    connected_since_ms = now;
                else if ((now - connected_since_ms) >= BRCMF_STABLE_RESET_MS &&
                         restart_rounds > 0) {
                    brcm_log("wlan: link stable for %ums, restart counter reset\n",
                            (unsigned)BRCMF_STABLE_RESET_MS);
                    restart_rounds = 0;
                }
            } else {
                connected_since_ms = 0;
            }
            continue;
        }
        brcm_worker_exited = false;

        restart_rounds++;

        /* Never park the thread for good: with the device dead and nobody
           left to restart it the box stays unreachable until reboot, so
           keep power-cycling the chip with a capped backoff instead. */
        uint32_t delay_ms = (restart_rounds <= 3) ? 5000 :
                (restart_rounds <= BRCMF_MAX_RESTART_ROUNDS) ? 10000 : 60000;
        if (restart_rounds == BRCMF_MAX_RESTART_ROUNDS + 1)
            brcm_log("wlan: %u restart rounds without recovery, backing off to 60s\n",
                    (unsigned)restart_rounds);
        brcm_log("wlan: worker exited, full restart #%u in %ums\n",
                (unsigned)restart_rounds, (unsigned)delay_ms);
        usleep(delay_ms * 1000);

        brcm_platform_reset();
        int ret = pthread_create(&brcm_worker_tid, NULL, brcm_worker_main, NULL);
        if (ret != 0)
            brcm_log("wlan: worker restart failed %d\n", ret);
    }
    return NULL;
}

int brcm_init(void){
    int ret;
    ret = mmc_hw_reset();
    if (ret) {
        /* The sd2 pad mux layout depends on the SoC stepping (C0 vs D0) and
           we cannot read the stepping from user space yet. Probe the other
           layout once instead of giving up on the radio. */
        brcm_log("wlan: mmc_hw_reset failed %d on %s, retrying on %s\n", ret,
                pi5_platform_is_d0() ? "D0" : "C0",
                pi5_platform_is_d0() ? "C0" : "D0");
        pi5_platform_set_d0(!pi5_platform_is_d0());
        pi5_platform_pins();
        pi5_platform_power_cycle();
        ret = mmc_hw_reset();
        if (ret) {
            brcm_log("wlan: mmc_hw_reset failed %d on both layouts\n", ret);
            return ret;
        }
        brcm_log("wlan: enumerated on %s layout\n",
                pi5_platform_is_d0() ? "D0" : "C0");
    }
    brcmf_sync_init();
    config_init(NULL);
    ret = pthread_create(&brcm_worker_tid, NULL, brcm_worker_main, NULL);
    if (ret != 0) {
        brcm_log("wlan: pthread_create failed %d\n", ret);
        return ret;
    }
    pthread_t tid;
    ret = pthread_create(&tid, NULL, brcm_lifecycle_thread, NULL);
    if (ret != 0) {
        brcm_log("wlan: lifecycle thread create failed %d\n", ret);
        return ret;
    }
    return 0;
}

int brcm_recv(uint8_t *buf, int len){
    if (bus == NULL || bus->rx_queue == NULL)
        return 0;
    int ret = queue_buffer_pop(bus->rx_queue, buf, len);
    if (ret > 0) {
        bus->rx_last_dequeue_ms = kernel_tic_ms(0);
        brcmf_rx_queue_resume_reads_if_room();
    }
    return ret;
}

int brcm_send(uint8_t *buf, int len){
    int depth;
    int ret;

    if (bus == NULL || bus->tx_queue == NULL)
        return 0;
    if (bus->state != CONNECTED)
        return 0;
    if (brcmf_tx_queue_should_block_writes()) {
        return 0;
    }

    /*
     * Capture whether the queue was empty before this push. An empty TX queue
     * means the worker had nothing to service and has ramped into its idle
     * park (sdhci_card_irq_wait), which until now was only broken early by a
     * card interrupt - i.e. by inbound RX. A lone outbound frame enqueued at
     * that moment (an SSH login prompt, the echo of a keystroke) therefore did
     * not reach the air until the park slice elapsed or the peer happened to
     * transmit, which is exactly the "output only shows up after I type" stall.
     */
    int was_empty = (queue_buffer_check(bus->tx_queue) == 0);

    ret = queue_buffer_push(bus->tx_queue, buf, len);
    if (ret <= 0) {
        bus->tx_queue_blocked = true;
        bus->tx_queue_drops++;
        brcmf_note_queue_drop("tx_queue", bus->tx_queue_drops,
                queue_buffer_check(bus->tx_queue));
        return 0;
    }

    depth = queue_buffer_check(bus->tx_queue);
    if (depth >= BRCMF_TX_QUEUE_HIGH_WATERMARK)
        bus->tx_queue_blocked = true;

    /*
     * Give TX the same edge-driven wake RX already has: kick the parked worker
     * so it drains this frame immediately instead of waiting out the idle
     * slice. Coalescing on the empty->non-empty edge keeps a bulk burst at one
     * kick (the first frame) rather than one wakeup syscall per frame - later
     * frames in the burst find the queue non-empty and the worker already
     * awake in its short STALL cadence.
     */
    if (was_empty)
        sdhci_card_irq_kick();

    return ret;
}

int brcm_connected(void)
{
    return bus != NULL && bus->state == CONNECTED;
}

int brcm_tx_writable(void)
{
    if (bus == NULL || bus->tx_queue == NULL)
        return 0;
    if (bus->state != CONNECTED)
        return 0;
    if (brcmf_tx_queue_should_block_writes())
        return 0;

    /*
     * Only report WR when the software queue is below the TX low/high
     * watermark hysteresis band and the firmware is not flow-blocking.
     * That stops writers before the ring is completely full, so write()
     * sees clean backpressure instead of probing the last slot and
     * triggering tx_queue overflow.
     */
    return 1;
}

int brcm_check_data(void){
    if (bus == NULL || bus->rx_queue == NULL)
        return 0;
    return queue_buffer_check(bus->rx_queue);
}
