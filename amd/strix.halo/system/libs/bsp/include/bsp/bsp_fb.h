#ifndef BSP_FRAMEBUFFER_H
#define BSP_FRAMEBUFFER_H

#include <ewoksys/dispinfo.h>

disp_info_t* bsp_get_fbinfo(void);
int32_t bsp_fb_init(uint32_t w, uint32_t h, uint32_t dep);
int32_t bsp_fb_dcn_handoff(uint64_t fb_phys, uint32_t width, uint32_t height,
        uint32_t pitch, uint32_t bpp);

#endif
