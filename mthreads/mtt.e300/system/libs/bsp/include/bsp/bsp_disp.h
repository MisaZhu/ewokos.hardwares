#ifndef MTT_E300_BSP_DISP_H
#define MTT_E300_BSP_DISP_H

#include <stdint.h>

int bsp_disp_init(void);
uint32_t* bsp_disp_fb(uint32_t* w, uint32_t* h, uint32_t* pitch);
void bsp_disp_present(void);
uint64_t bsp_disp_fb_phys(void);

#endif
