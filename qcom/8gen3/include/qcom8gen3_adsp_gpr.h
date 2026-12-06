/* PMIC GLINK battery-manager wire format for the SC8280XP ADSP.
 *
 * Reverse-engineered from the working mainline Linux driver on the TW220
 * (drivers/power/supply/qcom_battmgr.c, qcom_battmgr_sc8280xp_callback, and
 * drivers/rpmsg/qcom_glink_native.c).  Two facts matter:
 *
 *  1. battmgr rides the GLINK channel "PMIC_RTR_ADSP_APPS" as a plain rpmsg
 *     channel, but the glink transport does NOT frame payloads with the
 *     16-byte rpmsg_hdr.  __qcom_glink_send() puts the caller's buffer straight
 *     into the GLINK TX_DATA payload and qcom_glink_rx_data() hands the raw
 *     payload to the rpmsg callback (src/dst are RPMSG_ADDR_ANY and never go on
 *     the wire).  So the on-wire bytes are just the PMIC GLINK message itself,
 *     immediately after the GLINK data-frame header.  Adding an rpmsg_hdr here
 *     makes the ADSP read owner=0 and drop the request.
 *
 *  2. On SC8280XP the state of charge is NOT obtained with BAT_PROPERTY_GET
 *     (0x30, that is the sm8350 path).  The driver sends BAT_INFO (0x9) to learn
 *     last_full_capacity, then BAT_STATUS (0x1) for the live capacity, and
 *     computes percent = 100 * capacity / last_full_capacity (both in mWh).
 */
#ifndef QCOM8GEN3_ADSP_GPR_H
#define QCOM8GEN3_ADSP_GPR_H

#include <stddef.h>
#include <stdint.h>

#define QCOM8GEN3_PMIC_GLINK_CHANNEL         "PMIC_RTR_ADSP_APPS"

/* PMIC GLINK message header (struct pmic_glink_hdr). */
#define QCOM8GEN3_BATTMGR_OWNER              0x0000800aU /* PMIC_GLINK_OWNER_BATTMGR */
#define QCOM8GEN3_BATTMGR_REQ_RESP           1U
#define QCOM8GEN3_BATTMGR_NOTIFY             2U

#define QCOM8GEN3_BATTMGR_BAT_STATUS         0x01U
#define QCOM8GEN3_BATTMGR_BAT_INFO           0x09U

/* struct qcom_battmgr_update_request: hdr(12) + battery_id(4). */
#define QCOM8GEN3_BATTMGR_UPDATE_REQ_SIZE    16U
/* BAT_STATUS response: hdr(12) + status(7 * u32 = 28). */
#define QCOM8GEN3_BATTMGR_STATUS_MSG_SIZE    40U
/* BAT_INFO response: we only need up to last_full_capacity (offset 20 + 4). */
#define QCOM8GEN3_BATTMGR_INFO_MIN_SIZE      24U

/* status.battery_state bits. */
#define QCOM8GEN3_BATT_STATE_DISCHARGING     (1U << 0)
#define QCOM8GEN3_BATT_STATE_CHARGING        (1U << 1)
#define QCOM8GEN3_BATT_STATE_CRITICAL        (1U << 2)

static inline void qcom8gen3_battmgr_put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8) & 0xffU);
    p[2] = (uint8_t)((v >> 16) & 0xffU);
    p[3] = (uint8_t)((v >> 24) & 0xffU);
}

static inline uint32_t qcom8gen3_battmgr_get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void qcom8gen3_battmgr_put_hdr(uint8_t *p, uint32_t type,
        uint32_t opcode) {
    qcom8gen3_battmgr_put_le32(p + 0, QCOM8GEN3_BATTMGR_OWNER);
    qcom8gen3_battmgr_put_le32(p + 4, type);
    qcom8gen3_battmgr_put_le32(p + 8, opcode);
}

/* Build a BAT_INFO / BAT_STATUS request (hdr + battery_id=0).  pkt must have
 * room for QCOM8GEN3_BATTMGR_UPDATE_REQ_SIZE bytes. */
static inline size_t qcom8gen3_battmgr_build_update_req(uint8_t *pkt,
        uint32_t opcode) {
    qcom8gen3_battmgr_put_hdr(pkt, QCOM8GEN3_BATTMGR_REQ_RESP, opcode);
    qcom8gen3_battmgr_put_le32(pkt + 12, 0U); /* battery_id */
    return QCOM8GEN3_BATTMGR_UPDATE_REQ_SIZE;
}

/* Parse a BAT_INFO response.  info layout after the 12-byte hdr:
 *   power_unit@12 (0 = mWh, 1 = mAh), design_capacity@16,
 *   last_full_capacity@20, battery_tech@24, design_voltage@28 (mV).
 * The capacity unit follows power_unit, so a reader that reports absolute
 * energy must carry it - upstream gates ENERGY_* on mWh and CHARGE_* on mAh.
 * Returns 0 and fills the capacities on a matching response, -1 otherwise.
 * Any out pointer may be NULL. */
static inline int qcom8gen3_battmgr_parse_info(const uint8_t *pkt, size_t len,
        uint32_t *last_full, uint32_t *design, uint32_t *power_unit) {
    if (pkt == NULL || len < QCOM8GEN3_BATTMGR_INFO_MIN_SIZE)
        return -1;
    if (qcom8gen3_battmgr_get_le32(pkt + 0) != QCOM8GEN3_BATTMGR_OWNER)
        return -1;
    if (qcom8gen3_battmgr_get_le32(pkt + 8) != QCOM8GEN3_BATTMGR_BAT_INFO)
        return -1;
    if (power_unit)
        *power_unit = qcom8gen3_battmgr_get_le32(pkt + 12);
    if (design)
        *design = qcom8gen3_battmgr_get_le32(pkt + 16);
    if (last_full)
        *last_full = qcom8gen3_battmgr_get_le32(pkt + 20);
    return 0;
}

/* Parse a BAT_STATUS response.  status layout after the 12-byte hdr:
 *   battery_state@12, capacity@16, rate@20, battery_voltage@24 (mV),
 *   power_state@28, charging_source@32, temperature@36.
 * Units, from qcom_battmgr_sc8280xp_callback() upstream:
 *   capacity     mWh (or mAh when info.power_unit == 1); upstream scales x1000
 *                for the uWh/uAh power-supply properties.
 *   rate         POWER, not current: upstream assigns it to power_now
 *                (POWER_SUPPLY_PROP_POWER_NOW) x1000, i.e. mW.  It is the
 *                field this board's sleep-drain instrument reads.
 *                SIGNED: upstream declares the destination field as
 *                `int power_now`, so a value with bit 31 set is negative.
 *                Which sign means discharging must be confirmed on device
 *                (compare a charger-plugged reading against an unplugged
 *                one) - do not assume it from the type alone.
 *   temperature  0.01 degC: upstream divides by 10 for the 0.1 degC TEMP
 *                property.
 * Returns 0 on a matching response, -1 otherwise.  Any out pointer may be NULL. */
static inline int qcom8gen3_battmgr_parse_status(const uint8_t *pkt, size_t len,
        uint32_t *capacity, uint32_t *state, uint32_t *source,
        uint32_t *voltage, uint32_t *rate, uint32_t *temperature) {
    if (pkt == NULL || len < QCOM8GEN3_BATTMGR_STATUS_MSG_SIZE)
        return -1;
    if (qcom8gen3_battmgr_get_le32(pkt + 0) != QCOM8GEN3_BATTMGR_OWNER)
        return -1;
    if (qcom8gen3_battmgr_get_le32(pkt + 8) != QCOM8GEN3_BATTMGR_BAT_STATUS)
        return -1;
    if (state)
        *state = qcom8gen3_battmgr_get_le32(pkt + 12);
    if (capacity)
        *capacity = qcom8gen3_battmgr_get_le32(pkt + 16);
    if (rate)
        *rate = qcom8gen3_battmgr_get_le32(pkt + 20);
    if (voltage)
        *voltage = qcom8gen3_battmgr_get_le32(pkt + 24);
    if (source)
        *source = qcom8gen3_battmgr_get_le32(pkt + 32);
    if (temperature)
        *temperature = qcom8gen3_battmgr_get_le32(pkt + 36);
    return 0;
}

#endif