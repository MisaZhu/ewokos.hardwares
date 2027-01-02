/* Host test for the gaokun3 backlight DCS packet encoding and scaling. */
#include <stdint.h>
#include <stdio.h>

#include "../gaokun_backlight_proto.h"

static unsigned checks;
static unsigned failures;

#define CHECK(x)                                                                                   \
    do {                                                                                           \
        checks++;                                                                                  \
        if (!(x)) {                                                                                \
            printf("FAIL %d: %s\n", __LINE__, #x);                                                 \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

int main(void) {
    uint32_t word0 = gaokun_backlight_fifo_word0();
    uint32_t word1 = gaokun_backlight_fifo_word1(0xabcU);
    uint32_t i;

    /* The reference percentage mapping and the ewokos 0..255 level mapping
     * agree at the 60% boot default. */
    CHECK(gaokun_backlight_raw_from_percent(1U) == 41U);
    CHECK(gaokun_backlight_raw_from_percent(50U) == 2048U);
    CHECK(gaokun_backlight_raw_from_percent(60U) == 0x999U);
    CHECK(gaokun_backlight_raw_from_percent(100U) == 0xfffU);
    CHECK(gaokun_backlight_raw_from_level(1U) == 16U);
    CHECK(gaokun_backlight_raw_from_level(153U) == 0x999U);
    CHECK(gaokun_backlight_raw_from_level(255U) == 0xfffU);
    for (i = 1U; i < 255U; i++)
        CHECK(gaokun_backlight_raw_from_level(i) <= gaokun_backlight_raw_from_level(i + 1U));

    /* Two FIFO words are a 4-byte header + 4-byte padded DCS long write:
     * little-endian bytes 03 00 39 c0 | 51 0a bc ff. */
    CHECK(word0 == 0xc0390003U);
    CHECK(word1 == 0xffbc0a51U);
    CHECK((word0 & 0xffU) == 3U);
    CHECK(((word0 >> 8) & 0xffU) == 0U);
    CHECK(((word0 >> 16) & 0xffU) == 0x39U);
    CHECK(((word0 >> 24) & 0xffU) == 0xc0U);
    CHECK((word1 & 0xffU) == GK_BACKLIGHT_DCS_BRIGHTNESS);
    CHECK(((word1 >> 8) & 0xffU) == 0x0aU);
    CHECK(((word1 >> 16) & 0xffU) == 0xbcU);
    CHECK(((word1 >> 24) & 0xffU) == 0xffU);
    CHECK(gaokun_backlight_fifo_word1(0xfffU) == 0xffff0f51U);
    CHECK(gaokun_backlight_fifo_word1(0x000U) == 0xff000051U);

    printf("gaokun_backlight_proto_test: %u checks, %u failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
