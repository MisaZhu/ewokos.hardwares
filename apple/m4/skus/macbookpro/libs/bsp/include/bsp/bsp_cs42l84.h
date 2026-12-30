#ifndef BSP_CS42L84_H
#define BSP_CS42L84_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t devid;
    uint8_t revid;
    uint8_t plugged;
    int ready;
} bsp_cs42l84_info_t;

int bsp_cs42l84_init(bsp_cs42l84_info_t* info);
int bsp_cs42l84_read8(uint16_t reg, uint8_t* val);
int bsp_cs42l84_write8(uint16_t reg, uint8_t val);
int bsp_cs42l84_update_bits(uint16_t reg, uint8_t mask, uint8_t val);
int bsp_cs42l84_plugged(void);
int bsp_cs42l84_hs_type(void);
int bsp_cs42l84_capture_on(void);
void bsp_cs42l84_capture_off(void);
int bsp_cs42l84_unmute_48k(void);
int bsp_cs42l84_unmute_rate(uint32_t rate);
int bsp_cs42l84_mute(void);
int bsp_cs42l84_set_dac_volume(uint16_t code);
/* Remote headset button edges (CS42L84 REMOTE_BUTTON_STATUS1 / short key). */
#define BSP_CS42L84_BTN_PLAYPAUSE 1
#define BSP_CS42L84_BTN_VOL_DOWN  2
#define BSP_CS42L84_BTN_VOL_UP    4
int bsp_cs42l84_remote_poll(void);

#ifdef __cplusplus
}
#endif

#endif
