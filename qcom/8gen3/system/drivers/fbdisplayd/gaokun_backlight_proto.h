#ifndef GAOKUN_BACKLIGHT_PROTO_H
#define GAOKUN_BACKLIGHT_PROTO_H

#include <stdint.h>

/*
 * HX83121A brightness is a 12-bit DCS 0x51 long write.  The TPG FIFO path
 * feeds two 32-bit words:
 *   word0 = { wc=3, wc_hi=0, DI=0x39, LAST|LONG=0xc0 }
 *   word1 = { 0x51, high nibble, low byte, 0xff padding }
 * The panel takes the value MSB-first as a 12-bit number.
 */
#define GK_BACKLIGHT_DCS_BRIGHTNESS 0x51U

static inline uint16_t gaokun_backlight_raw_from_percent(uint32_t percent) {
    return (uint16_t)((percent * 0xfffU + 50U) / 100U);
}

static inline uint16_t gaokun_backlight_raw_from_level(uint32_t level) {
    return (uint16_t)((level * 0xfffU + 127U) / 255U);
}

static inline uint32_t gaokun_backlight_fifo_word0(void) {
    return 0xc0390003U; /* 3-byte DCS long write, last packet */
}

static inline uint32_t gaokun_backlight_fifo_word1(uint16_t raw) {
    return 0xff000000U | GK_BACKLIGHT_DCS_BRIGHTNESS |
           ((uint32_t)((raw >> 8) & 0x0fU) << 8) |
           ((uint32_t)(raw & 0xffU) << 16);
}

#endif
