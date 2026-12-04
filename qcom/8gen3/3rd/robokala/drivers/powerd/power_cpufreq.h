/*
 * power_cpufreq.h - CPU frequency floor for board sleep on the Robo & Kala
 * TW220 (Qualcomm SC8280XP).
 *
 * The SC8280XP CPU clocks are owned by the EPSS hardware block (the one
 * Linux drives through qcom-cpufreq-hw, "qcom,cpufreq-epss"): software
 * only writes a row index of the firmware-populated frequency LUT and the
 * hardware sequences PLL and rail voltage on its own.  UEFI hands both
 * clusters over at a mid-table row and nothing else in EwokOS ever moves
 * them, so without this the board sleeps at its full awake frequency and
 * voltage - and core 0, which never powers down, pays for it the whole
 * time.
 *
 * Sleep drops both clusters to LUT row 0 (the lowest frequency and
 * voltage the firmware table offers).  Awake, both are pinned to the
 * highest LUT row that does not exceed the requested rate - 2000 MHz on
 * cores 0..3 and 2300 MHz on cores 4..7 - which is above the mid-table
 * row UEFI hands over.
 */
#ifndef POWER_CPUFREQ_H
#define POWER_CPUFREQ_H

#include <stddef.h>

/* Map the EPSS window and validate both frequency domains (read-only).
 * Returns 0 when at least one domain is usable, -1 otherwise (the
 * sleep/wake hooks are then no-ops).  Safe to call more than once. */
int power_cpufreq_init(void);

/* Request LUT row 0 on every usable domain.  No-op when already floored. */
void power_cpufreq_sleep(void);

/* Vote the awake row on every usable domain.  Returns 0 when at least one
 * domain was voted, -1 otherwise.  Needs power_cpufreq_init(). */
int power_cpufreq_awake(void);

/* Vote the awake rows again after a sleep.  No-op when not floored. */
void power_cpufreq_wake(void);

/* Live frequency of both domains as "<dom0>/<dom1>MHz" (or "n/a"), read
 * back from the hardware.  Always NUL-terminates. */
void power_cpufreq_status(char* buf, size_t size);

/* Read-only dump of both domains (LUT rows, paired voltage rows, votes,
 * live state) on stdout.  Writes nothing, so it is safe next to a running
 * daemon.  Needs power_cpufreq_init() first. */
void power_cpufreq_dump(void);

#endif
