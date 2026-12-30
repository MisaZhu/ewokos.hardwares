#ifndef BSP_TAS2764_H
#define BSP_TAS2764_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t pwr_ctrl;
    uint8_t rev;
    int ready;
} bsp_tas2764_info_t;

int bsp_tas2764_init(bsp_tas2764_info_t* info);
int bsp_tas2764_read(uint16_t reg, uint8_t* val);
int bsp_tas2764_write(uint16_t reg, uint8_t val);
int bsp_tas2764_update_bits(uint16_t reg, uint8_t mask, uint8_t val);
int bsp_tas2764_set_unmuted(int unmuted);
int bsp_tas2764_set_volume(uint8_t dvc);
int bsp_tas2764_configure_48k(void);
int bsp_tas2764_read_faults(uint8_t latched[6]);
int bsp_tas2764_clear_faults(void);
int bsp_tas2764_group_fail(void);
int bsp_tas2764_group_failed(void);

#ifdef __cplusplus
}
#endif

#endif
