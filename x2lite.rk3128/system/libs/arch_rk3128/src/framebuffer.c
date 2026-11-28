#include <string.h>
#include <arch/rk3128/framebuffer.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <ewoksys/mmio.h>

static disp_info_t _fb_info;

typedef struct {
    uint32_t width;
    uint32_t height;
    uint32_t vwidth;
    uint32_t vheight;
    uint32_t bytes;
    uint32_t depth;
    uint32_t ignorex;
    uint32_t ignorey;
    void * pointer;
    uint32_t size;
} fb_init_t;

int32_t rk3128_fb_init(uint32_t w, uint32_t h, uint32_t dep) {
    (void)w;
    (void)h;
    (void)dep;

    sys_info_t sysinfo;
    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo);

    _fb_info.width = 1024;
    _fb_info.height = 600;
    _fb_info.vwidth = 1024;
    _fb_info.vheight = 600;
    _fb_info.depth = 32;
    _fb_info.pitch = _fb_info.width*(_fb_info.depth/8);

    _fb_info.pointer = sysinfo.sys_dma.v_base + sysinfo.sys_dma.size; //GPU addr to ARM addr
    _fb_info.size = _fb_info.width*_fb_info.height*4;
    _fb_info.size_max = (_fb_info.size + 4095)&(~4095);
    _fb_info.xoffset = 0;
    _fb_info.yoffset = 0;
    _fb_info.phy_base = 0x6dd00000;

    syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)_fb_info.pointer, (ewokos_addr_t)_fb_info.phy_base, (ewokos_addr_t)_fb_info.size_max);

    return 0;
}

disp_info_t* rk3128_get_fbinfo(void) {
    return &_fb_info;
}
