/* Restricted QCOM8GEN3 ADSP (SC8280XP ADSP, PAS id 1) platform-control ABI.
 *
 * This is the kernel-side door for the ADSP bring-up.  It is deliberately
 * narrow: the caller can ask for the ABI, boot the signed firmware the kernel
 * has staged, and stop the remote processor.  No caller-selected SMC function
 * or destination address is ever accepted - the same model as qcom8gen3_npu.h and
 * qcom8gen3_gpu_pas.h.
 *
 * Phase 1 only authenticates and resets the ADSP.  SMP2P/GLINK/rpmsg and the
 * RPMh power-domain vote are intentionally absent and belong to a later phase.
 */
#ifndef QCOM8GEN3_ADSP_PAS_H
#define QCOM8GEN3_ADSP_PAS_H

#include <stdint.h>

#define QCOM8GEN3_ADSP_ABI_BASE   0x51384100u
#define QCOM8GEN3_ADSP_ABI        0x51384101u

/* op codes (QUERY/BOOT/STOP/STATUS only; no five-step ABI in Phase 1). */
#define QCOM8GEN3_ADSP_PAS_QUERY  (QCOM8GEN3_ADSP_ABI_BASE + 0x00u) /* 0, 0 -> ABI */
#define QCOM8GEN3_ADSP_PAS_BOOT   (QCOM8GEN3_ADSP_ABI_BASE + 0x05u) /* owned DMA PA, size */
#define QCOM8GEN3_ADSP_PAS_STOP   (QCOM8GEN3_ADSP_ABI_BASE + 0x06u) /* 0, 0 */
#define QCOM8GEN3_ADSP_PAS_STATUS (QCOM8GEN3_ADSP_ABI_BASE + 0x07u) /* 0, 0 -> state bits */

/* Battery-manager (PMIC GLINK battmgr) transport door.  Distinct from the PAS
 * door: PAS boots the ADSP, BATTMGR queries the real battery state once the
 * GLINK/GPR transport to the charger_pd service is up (Phase 2/3). */
#define QCOM8GEN3_ADSP_BATTMGR_QUERY    (QCOM8GEN3_ADSP_ABI_BASE + 0x10u) /* 0, 0 -> ABI */
#define QCOM8GEN3_ADSP_BATTMGR_CAPACITY (QCOM8GEN3_ADSP_ABI_BASE + 0x11u) /* 0, 0 -> packed */
#define QCOM8GEN3_ADSP_BATTMGR_ABI      0x51384110u

/* Packed return value of BATTMGR_CAPACITY: low byte capacity 0..100, then
 * charging/present flags.  Negative values are QCOM8GEN3_ADSP_PAS_* errors. */
#define QCOM8GEN3_ADSP_BATT_CAP_MASK    0xffu
#define QCOM8GEN3_ADSP_BATT_CHARGING    (1u << 8)
#define QCOM8GEN3_ADSP_BATT_PRESENT     (1u << 9)

/* Read-only battery telemetry: the BAT_STATUS / BAT_INFO fields the capacity
 * door computes away.  Strictly a read of what the ADSP firmware already
 * reports - no write path, no caller-supplied address, same narrow model as
 * the doors above.
 *
 * arg selects one packed pair of raw 32-bit fields (high 32 | low 32):
 *   POWER     battery_voltage | rate    voltage mV unsigned; rate is POWER in
 *                                      mW (upstream maps it to power_now, not
 *                                      a current) and is SIGNED
 *   CAPACITY  capacity | last_full      unit follows power_unit (0 mWh, 1 mAh)
 *   THERMAL   temperature | power_unit  temperature is 0.01 degC
 *   STATE     battery_state | charging_source
 *
 * rate is the only signed field and is deliberately packed into the LOW half:
 * callers detect errors by casting the result to int64_t and testing < 0, so
 * a negative rate in the high half would be indistinguishable from an error
 * code.  With it low, and every other field unsigned and far below 2^31 in its
 * real unit, bit 63 is never set by a legitimate value.
 *
 * size is a refresh flag, not a length: 1 forces a fresh BAT_STATUS round
 * trip, 0 reads the cache that the capacity door refreshes on its own call.
 * That split is what lets a sleep-time logger sample for free - the capacity
 * door already transacts on the same 10 s tick, so a cached read adds no
 * ADSP traffic and does not perturb the drain it is measuring. */
#define QCOM8GEN3_ADSP_BATTMGR_TELEMETRY (QCOM8GEN3_ADSP_ABI_BASE + 0x12u) /* sel, refresh */
#define QCOM8GEN3_ADSP_BATT_TELEM_POWER     0u
#define QCOM8GEN3_ADSP_BATT_TELEM_CAPACITY  1u
#define QCOM8GEN3_ADSP_BATT_TELEM_THERMAL   2u
#define QCOM8GEN3_ADSP_BATT_TELEM_STATE     3u
#define QCOM8GEN3_ADSP_BATT_TELEM_MAX       3u
#define QCOM8GEN3_ADSP_BATT_TELEM_REFRESH   1u  /* size: force a BAT_STATUS round trip */
/* Audio (AudioReach/SPF GPR over the "adsp_apps" GLINK channel) transport
 * door.  The kernel owns the single GLINK FIFO shared with battmgr; the audio
 * channel is opened lazily on first use.  SEND takes an owned DMA buffer with
 * a bare GPR packet and puts it on the wire as-is (the stock ADSP packet
 * router expects no rpmsg header); RECV copies one reassembled bare GPR
 * packet into an owned DMA buffer. */
#define QCOM8GEN3_ADSP_AUDIO_QUERY  (QCOM8GEN3_ADSP_ABI_BASE + 0x20u) /* 0, 0 -> ABI */
#define QCOM8GEN3_ADSP_AUDIO_STATUS (QCOM8GEN3_ADSP_ABI_BASE + 0x21u) /* 0, 0 -> state bits */
#define QCOM8GEN3_ADSP_AUDIO_SEND   (QCOM8GEN3_ADSP_ABI_BASE + 0x22u) /* owned DMA PA, size<=1024; 1 = retry */
#define QCOM8GEN3_ADSP_AUDIO_RECV   (QCOM8GEN3_ADSP_ABI_BASE + 0x23u) /* owned DMA PA, capacity<=512; 0 = empty */
#define QCOM8GEN3_ADSP_AUDIO_DIAG   (QCOM8GEN3_ADSP_ABI_BASE + 0x24u) /* owned DMA PA, capacity<=4096; drains diag lines, 0 = empty */
#define QCOM8GEN3_ADSP_AUDIO_ABI    0x51384120u

/* AUDIO_SEND returns this when no remote intent is available yet; the caller
 * must poll AUDIO_RECV / retry later (never busy-wait on the door). */
#define QCOM8GEN3_ADSP_AUDIO_RETRY  1

/* AUDIO_STATUS state bits. */
#define QCOM8GEN3_ADSP_AUDIO_STATE_OPEN  (1u << 0) /* adsp_apps channel opened */
#define QCOM8GEN3_ADSP_AUDIO_STATE_READY (1u << 1) /* remote intents advertised */

#define QCOM8GEN3_ADSP_PAS_BUSY        (-1201)
#define QCOM8GEN3_ADSP_PAS_UNSUPPORTED (-1202)
#define QCOM8GEN3_ADSP_PAS_INVALID     (-1203)
#define QCOM8GEN3_ADSP_PAS_FAILED      (-1204)
#define QCOM8GEN3_ADSP_PAS_POWER       (-1205)  /* power vote failed */
#define QCOM8GEN3_ADSP_PAS_INIT        (-1206)  /* PAS_INIT_IMAGE failed */
#define QCOM8GEN3_ADSP_PAS_MEM         (-1207)  /* PAS_MEM_SETUP failed */
#define QCOM8GEN3_ADSP_PAS_AUTH        (-1208)  /* PAS_AUTH_AND_RESET failed */

/* PAS_STATUS state bits. BOOTED = PAS_AUTH_AND_RESET succeeded. */
#define QCOM8GEN3_ADSP_STATE_BOOTED       (1u << 0)

/* SC8280XP ADSP PAS id and carveout, from upstream sc8280xp.dtsi:
 *   remoteproc_adsp is "qcom,sc8280xp-adsp-pas" -> sm8250_adsp_resource
 *   (.pas_id = 1), memory-region = <&pil_adsp_mem> = adsp-region@86c00000
 *   (32 MiB). */
#define QCOM8GEN3_ADSP_PAS_ID     1u
#define QCOM8GEN3_ADSP_CARVEOUT   0x86c00000ULL
#define QCOM8GEN3_ADSP_SPAN       0x2000000ULL

uint64_t platform_control_adsp(uint64_t op, uint64_t arg, uint64_t size);

#endif
