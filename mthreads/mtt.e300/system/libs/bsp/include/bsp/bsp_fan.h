#ifndef E300_BSP_FAN_H
#define E300_BSP_FAN_H

#include <stdint.h>

int bsp_fan_init(void);
int bsp_fan_set_percent(int percent);
int bsp_fan_status(int *percent, uint32_t *period_ns, uint32_t *raw_duty,
        int *enabled);

#endif
