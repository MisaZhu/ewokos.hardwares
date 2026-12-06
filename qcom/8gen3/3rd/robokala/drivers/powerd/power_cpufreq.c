/*
 * power_cpufreq.c - CPU frequency floor for board sleep on the Robo & Kala
 * TW220 (Qualcomm SC8280XP).
 *
 * Register layout and semantics are mainline Linux's epss_soc_data
 * (drivers/cpufreq/qcom-cpufreq-hw.c), at the addresses the mainline
 * sc8280xp.dtsi gives cpufreq@18591000:
 *   domain 0 (cores 0..3, Cortex-A78C)  0x18591000
 *   domain 1 (cores 4..7, Cortex-X1C)   0x18592000
 * Each domain carries a firmware-populated LUT (frequency row at 0x100,
 * voltage row at 0x200, 4 bytes per row, ascending) and one perf-state
 * vote per core at 0x320.  A vote is a LUT row index; the domain runs at
 * the highest vote and the hardware moves PLL and rail by itself, so the
 * whole "driver" is a 32-bit store - there is no voltage to sequence and
 * no SPMI access here.
 *
 * Verified on this board: UEFI leaves the votes at {11,0,0,0} (1440 MHz,
 * 740 mV) and {8,0,0,0} (1747 MHz, 720 mV) with per-core DCVS enabled;
 * writing row 0 lands 300 MHz / 592 mV and 825.6 MHz / 576 mV within
 * 10 ms (domain-state readback), and writing the old row brings the old
 * frequency back.
 *
 * Awake, both domains are pinned to a requested operating point above the
 * one UEFI leaves behind: 2000 MHz on cores 0..3 and 2300 MHz on cores
 * 4..7.  A row is L * 19.2 MHz, so no exact row exists for either target
 * and the highest row that does not exceed it is used (1996.8 MHz /
 * 876 mV and 2284.8 MHz / 840 mV on this board, see `powerd --cpufreq`).
 * Sleep still parks both domains on row 0, the lowest frequency and
 * voltage the firmware table offers.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>

#include "power_cpufreq.h"

/* The domains sit at +0x1000/+0x2000 of a 16K page (the kernel's page
 * size here), so the window starts one register block lower.  powerd's
 * own VA slot, past the TLMM window at 0x5a200000..0x5a500000. */
#define EPSS_PHY           0x18590000ULL
#define EPSS_VA            0x5a600000ULL
#define EPSS_SIZE          0x00004000U
#define EPSS_DOMAINS       2U
#define EPSS_DOMAIN_OFF(d) (0x1000U + (uint32_t)(d) * 0x1000U)
#define EPSS_DOMAIN_CORES  4U

#define REG_ENABLE         0x000U
#define REG_DOMAIN_STATE   0x020U
#define REG_DCVS_CTRL      0x0b0U
#define REG_FREQ_LUT       0x100U
#define REG_VOLT_LUT       0x200U
#define REG_PERF_STATE     0x320U
#define LUT_ROW_SIZE       4U
#define LUT_MAX_ENTRIES    40U
#define LUT_SRC(row)       ((row) >> 30)
#define LUT_L_VAL(row)     ((row) & 0xffU)

/* PLL reference (RPMH CXO, 19.2 MHz) and the fixed rate of a LUT row with
 * no PLL source (GPLL0 / 2). */
#define XO_KHZ             19200U
#define ALT_KHZ            300000U
/* The row every domain is parked on while the board sleeps. */
#define SLEEP_ROW          0U
/* Awake rate requested per domain, in kHz.  Rows are L * 19.2 MHz, so the
 * highest row at or below the target is voted. */
static const uint32_t _awake_khz[EPSS_DOMAINS] = { 2000000U, 2300000U };

typedef struct {
    bool     ok;
    uint32_t votes;                     /* 1, or one per core (per-core DCVS) */
    uint32_t rows;                      /* valid LUT rows */
    bool     awake_ok;                  /* a row at or below the target exists */
    uint32_t awake_row;                 /* that row, voted while awake */
} epss_domain_t;

static volatile uint8_t* _epss;
static epss_domain_t _dom[EPSS_DOMAINS];
static bool _floored;

static inline uint32_t rd(uint32_t d, uint32_t off) {
    return *(volatile uint32_t*)(_epss + EPSS_DOMAIN_OFF(d) + off);
}

static inline void wr(uint32_t d, uint32_t off, uint32_t value) {
    *(volatile uint32_t*)(_epss + EPSS_DOMAIN_OFF(d) + off) = value;
}

static uint32_t row_khz(uint32_t row) {
    return LUT_SRC(row) ? LUT_L_VAL(row) * XO_KHZ : ALT_KHZ;
}

/* A domain is usable when the hardware is enabled and its LUT really
 * starts at the lowest frequency.  The table ends at the first repeated
 * row (the firmware pads the tail with copies of the last one). */
static void domain_probe(uint32_t d) {
    epss_domain_t* dom = &_dom[d];
    uint32_t prev = 0;
    uint32_t i;

    dom->ok = false;
    if (!(rd(d, REG_ENABLE) & 0x1U))
        return;
    dom->votes = (rd(d, REG_DCVS_CTRL) & 0x1U) ? EPSS_DOMAIN_CORES : 1U;
    for (i = 0; i < LUT_MAX_ENTRIES; i++) {
        uint32_t row = rd(d, REG_FREQ_LUT + i * LUT_ROW_SIZE);
        if (i > 0 && row == prev)
            break;
        if (i > 0 && row_khz(row) <= row_khz(prev))
            return;
        prev = row;
    }
    dom->rows = i;
    dom->ok = dom->rows > 1;
    /* Highest row that does not exceed the requested awake rate.  The table
     * is ascending (checked above), so the last match is the one to vote. */
    dom->awake_ok = false;
    dom->awake_row = SLEEP_ROW;
    for (i = 0; i < dom->rows; i++) {
        if (row_khz(rd(d, REG_FREQ_LUT + i * LUT_ROW_SIZE)) <= _awake_khz[d]) {
            dom->awake_row = i;
            dom->awake_ok = true;
        }
    }
}

int power_cpufreq_init(void) {
    uint32_t d;

    if (_epss == NULL) {
        if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)EPSS_VA,
                (ewokos_addr_t)EPSS_PHY, (ewokos_addr_t)EPSS_SIZE) != EPSS_VA) {
            slog("qcom8gen3 powerd: cpufreq EPSS mapping failed\n");
            return -1;
        }
        _epss = (volatile uint8_t*)(uintptr_t)EPSS_VA;
        for (d = 0; d < EPSS_DOMAINS; d++)
            domain_probe(d);
    }
    for (d = 0; d < EPSS_DOMAINS; d++) {
        if (_dom[d].ok)
            return 0;
    }
    return -1;
}

void power_cpufreq_sleep(void) {
    uint32_t d, i;

    if (_epss == NULL || _floored)
        return;
    for (d = 0; d < EPSS_DOMAINS; d++) {
        epss_domain_t* dom = &_dom[d];
        if (!dom->ok)
            continue;
        for (i = 0; i < dom->votes; i++) {
            if (rd(d, REG_PERF_STATE + i * 4U) != SLEEP_ROW)
                wr(d, REG_PERF_STATE + i * 4U, SLEEP_ROW);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    _floored = true;
}

int power_cpufreq_awake(void) {
    uint32_t d, i;
    bool any = false;

    if (_epss == NULL)
        return -1;
    for (d = 0; d < EPSS_DOMAINS; d++) {
        epss_domain_t* dom = &_dom[d];
        if (!dom->ok || !dom->awake_ok)
            continue;
        for (i = 0; i < dom->votes; i++)
            wr(d, REG_PERF_STATE + i * 4U, dom->awake_row);
        slog("qcom8gen3 powerd: cpufreq dom%u awake row %u\n", d,
                dom->awake_row);
        any = true;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return any ? 0 : -1;
}

void power_cpufreq_wake(void) {
    if (_epss == NULL || !_floored)
        return;
    (void)power_cpufreq_awake();
    _floored = false;
}

/* The domain state reports the PLL L value the hardware is running at;
 * translate it through the LUT so a source-less row reads as its real
 * rate. */
static uint32_t domain_khz(uint32_t d) {
    uint32_t lval = LUT_L_VAL(rd(d, REG_DOMAIN_STATE));
    uint32_t i;

    for (i = 0; i < _dom[d].rows; i++) {
        uint32_t row = rd(d, REG_FREQ_LUT + i * LUT_ROW_SIZE);
        if (LUT_L_VAL(row) == lval)
            return row_khz(row);
    }
    return lval * XO_KHZ;
}

static void print_mhz(uint32_t khz) {
    printf("%u.%03u", (unsigned)(khz / 1000U), (unsigned)(khz % 1000U));
}

/* Read-only dump of both domains for `powerd --cpufreq`: the enable/DCVS
 * state, every LUT row with its decoded rate and the paired voltage row,
 * the current per-core votes and the live domain state.  Nothing is
 * written, so it is safe to run while the daemon owns the same window. */
void power_cpufreq_dump(void) {
    uint32_t d, i;

    if (_epss == NULL) {
        printf("cpufreq: EPSS window not mapped\n");
        return;
    }
    for (d = 0; d < EPSS_DOMAINS; d++) {
        epss_domain_t* dom = &_dom[d];

        printf("domain %u: base 0x%08x enable=0x%08x dcvs=0x%08x rows=%u "
                "votes=%u usable=%s awake_target=%u kHz awake_row=%u\n", d,
                (unsigned)(EPSS_PHY + EPSS_DOMAIN_OFF(d)),
                rd(d, REG_ENABLE), rd(d, REG_DCVS_CTRL), dom->rows,
                dom->votes, dom->ok ? "yes" : "no",
                (unsigned)_awake_khz[d], dom->awake_row);
        for (i = 0; i < dom->rows; i++) {
            uint32_t row = rd(d, REG_FREQ_LUT + i * LUT_ROW_SIZE);

            printf("  row %2u: raw 0x%08x src=%u L=%3u freq ", i, row,
                    (unsigned)LUT_SRC(row), (unsigned)LUT_L_VAL(row));
            print_mhz(row_khz(row));
            printf(" MHz volt 0x%08x\n", rd(d, REG_VOLT_LUT + i * LUT_ROW_SIZE));
        }
        printf("  votes:");
        for (i = 0; i < dom->votes; i++)
            printf(" %u", rd(d, REG_PERF_STATE + i * 4U));
        printf("\n  state=0x%08x live ", rd(d, REG_DOMAIN_STATE));
        print_mhz(domain_khz(d));
        printf(" MHz\n");
    }
}

void power_cpufreq_status(char* buf, size_t size) {
    if (size == 0)
        return;
    if (_epss == NULL || !_dom[0].ok || !_dom[1].ok) {
        snprintf(buf, size, "n/a");
        return;
    }
    snprintf(buf, size, "%u/%uMHz", (unsigned)(domain_khz(0) / 1000U),
            (unsigned)(domain_khz(1) / 1000U));
}
