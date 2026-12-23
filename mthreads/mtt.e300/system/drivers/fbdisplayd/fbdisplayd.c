#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <displayd/displayd.h>
#include <graph/graph.h>
#include <ewoksys/dispinfo.h>
#include <bsp/bsp_disp.h>

static disp_info_t _info;

static uint32_t blt(const disp_info_t* fbinfo, const graph_t* g) {
    if (g == NULL || fbinfo->depth != 32)
        return 0;
    uint32_t fw = 0, fh = 0, fpitch = 0;
    uint32_t* back = bsp_disp_fb(&fw, &fh, &fpitch);
    if (back == NULL)
        return 0;
    uint8_t* dst = (uint8_t*)back;
    const uint32_t* src = g->buffer;
    if (g->w <= 0 || g->h <= 0)
        return 0;
    uint32_t gw = (uint32_t)g->w, gh = (uint32_t)g->h;
    uint32_t w = gw < fw ? gw : fw;
    uint32_t h = gh < fh ? gh : fh;
    for (uint32_t y = 0; y < h; y++)
        memcpy(dst + y * fpitch, src + y * g->w, w * 4u);
    __asm__ volatile("dmb sy" ::: "memory");
    bsp_disp_present();
    return w * h * 4u;
}

static disp_info_t* get_info(void) {
    return &_info;
}

static int32_t init(uint32_t w, uint32_t h, uint32_t dep) {
    (void)w; (void)h; (void)dep;
    if (bsp_disp_init() != 0)
        return -1;
    uint32_t fw = 0, fh = 0, fpitch = 0;
    uint32_t* fb = bsp_disp_fb(&fw, &fh, &fpitch);
    if (fb == NULL)
        return -1;
    memset(&_info, 0, sizeof(_info));
    _info.width = fw;
    _info.height = fh;
    _info.vwidth = fw;
    _info.vheight = fh;
    _info.pitch = fpitch;
    _info.depth = 32;
    _info.pointer = (ewokos_addr_t)(uintptr_t)fb;
    _info.size = fpitch * fh;
    _info.size_max = _info.size;
    _info.dma_id = -1;
    _info.phy_base = bsp_disp_fb_phys();
    _info.bus_base = _info.phy_base;
    return 0;
}

int main(int argc, char** argv) {
    (void)argc; (void)argv;
    displayd_t d;
    memset(&d, 0, sizeof(d));
    d.init = init;
    d.flush = blt;
    d.get_info = get_info;
    return fbdisplayd_run(&d, "/dev/disp0", 1920, 1080, "", 0);
}
