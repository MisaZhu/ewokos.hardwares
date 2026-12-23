#include <stdint.h>
#include <stdlib.h>
#include <bsp/bsp_fb.h>
#include <bsp/bsp_amdgpu.h>
#include <bsp/x86_pio.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <x86_platform.h>

#define PCI_CLASS_DISPLAY 0x03
#define PCI_CMD_IO_ENABLE 0x0001
#define PCI_CMD_MEM_ENABLE 0x0002
#define PCI_CMD_BUS_MASTER 0x0004

#define BOCHS_DISPI_INDEX_PORT 0x01CE
#define BOCHS_DISPI_DATA_PORT  0x01CF
#define BOCHS_DISPI_INDEX_ID   0x0
#define BOCHS_DISPI_INDEX_XRES 0x1
#define BOCHS_DISPI_INDEX_YRES 0x2
#define BOCHS_DISPI_INDEX_BPP  0x3
#define BOCHS_DISPI_INDEX_ENABLE 0x4
#define BOCHS_DISPI_INDEX_BANK 0x5
#define BOCHS_DISPI_INDEX_VIRT_WIDTH 0x6
#define BOCHS_DISPI_INDEX_VIRT_HEIGHT 0x7
#define BOCHS_DISPI_INDEX_X_OFFSET 0x8
#define BOCHS_DISPI_INDEX_Y_OFFSET 0x9
#define BOCHS_DISPI_INDEX_VIDEO_MEMORY_64K 0xA

#define BOCHS_DISPI_DISABLED    0x00
#define BOCHS_DISPI_ENABLED     0x01
#define BOCHS_DISPI_LFB_ENABLED 0x40
#define BOCHS_DISPI_NOCLEARMEM  0x80

#define BOCHS_DISPI_ID0 0xB0C0
#define BOCHS_DISPI_ID5 0xB0C5

#define X86_FB_DEF_W 1024
#define X86_FB_DEF_H 768
#define X86_FB_DEF_DEPTH 32
#define X86_FB_FALLBACK_PHY_BASE 0xFD000000u

/* 用户态帧缓冲窗口: PDPT[2] PD 384..447 (0xB0000000-0xB7FFFFFF)。内核的 fb
 * 控制台窗口占 PD 448 起 (X86_FB_VA 0xB8000000, 2MB 大页), VGA 文本在 PD 496;
 * 旧值 0xB8400000 (PD 450) 落在内核窗口里 —— 帧缓冲大于 4MB (真机 4K 是 33MB)
 * 时该 PD 项已是 2MB 大页, 内核的 next_table 会把大页当页表指针, 于是把页表项
 * 写进帧缓冲本身, 映射与画面同时被毁。 */
#define X86_USER_FB_VA       0x8100000000UL
#define X86_USER_FB_WINDOW   (128 * 1024 * 1024)

static disp_info_t _fbinfo;

static inline void fbinfo_reset(void) {
    _fbinfo = (disp_info_t){0};
}

static inline uint32_t align_up(uint32_t value, uint32_t align) {
    return (value + align - 1) & (~(align - 1));
}

static uint16_t bochs_read_reg(uint16_t index) {
    x86_outw(BOCHS_DISPI_INDEX_PORT, index);
    return x86_inw(BOCHS_DISPI_DATA_PORT);
}

static void bochs_write_reg(uint16_t index, uint16_t value) {
    x86_outw(BOCHS_DISPI_INDEX_PORT, index);
    x86_outw(BOCHS_DISPI_DATA_PORT, value);
}

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset) {
    return x86_pci_read32(bus, dev, func, offset);
}

static uint16_t pci_cfg_read16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset) {
    uint32_t value = pci_cfg_read32(bus, dev, func, offset);
    return (uint16_t)((value >> ((offset & 0x2) * 8)) & 0xFFFF);
}

static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t offset, uint16_t value) {
    x86_pci_write16(bus, dev, func, offset, value);
}

static int find_display_bar0(ewokos_addr_t* phy_base) {
    for (uint32_t bus = 0; bus < 256; ++bus) {
        for (uint8_t dev = 0; dev < 32; ++dev) {
            for (uint8_t func = 0; func < 8; ++func) {
                uint16_t vendor = pci_cfg_read16(bus, dev, func, 0x00);
                if (vendor == 0xFFFF) {
                    if (func == 0) {
                        break;
                    }
                    continue;
                }

                uint32_t class_reg = pci_cfg_read32(bus, dev, func, 0x08);
                uint8_t class_code = (uint8_t)(class_reg >> 24);
                if (class_code != PCI_CLASS_DISPLAY) {
                    continue;
                }

                uint16_t cmd = pci_cfg_read16(bus, dev, func, 0x04);
                cmd |= (PCI_CMD_IO_ENABLE | PCI_CMD_MEM_ENABLE | PCI_CMD_BUS_MASTER);
                pci_cfg_write16(bus, dev, func, 0x04, cmd);

                uint32_t bar0 = pci_cfg_read32(bus, dev, func, 0x10);
                if ((bar0 & 0x1) != 0 || (bar0 & ~0xFu) == 0) {
                    continue;
                }
                *phy_base = bar0 & ~0xFu;
                if ((bar0 & 0x6) == 0x4) {    /* 64-bit BAR0: high half in BAR1 */
                    *phy_base |= (uint64_t)(pci_cfg_read32(bus, dev, func, 0x14) &
                            ~0xFu) << 32;
                }
                return 0;
            }
        }
    }
    return -1;
}

disp_info_t* bsp_get_fbinfo(void) {
    return &_fbinfo;
}

/* A linear scan-out wants write-combining: mapped uncached, a 3840x2160x32
 * panel costs one uncached store per pixel, and fbdisplayd repaints the whole
 * frame every time. An older kernel that does not know SYS_MEM_MAP_WC answers
 * 0, so fall back to the uncached map instead of losing the framebuffer -
 * sys_mem_map drops a partial mapping before returning 0, so the retry starts
 * from a clean range. */
static int fb_map_scanout(void) {
    if (syscall3(SYS_MEM_MAP_WC, (ewokos_addr_t)_fbinfo.pointer,
            (ewokos_addr_t)_fbinfo.phy_base,
            (ewokos_addr_t)_fbinfo.size_max) != 0) {
        return 0;
    }
    if (syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)_fbinfo.pointer,
            (ewokos_addr_t)_fbinfo.phy_base,
            (ewokos_addr_t)_fbinfo.size_max) != 0) {
        return 0;
    }
    return -1;
}

int32_t bsp_fb_init(uint32_t w, uint32_t h, uint32_t dep) {
    sys_info_t sysinfo;
    ewokos_addr_t phy_base = X86_FB_FALLBACK_PHY_BASE;
    uint16_t bochs_id;
    uint16_t video_mem_64k;
    uint32_t vwidth;
    uint32_t vheight;
    uint32_t xoffset;
    uint32_t yoffset;
    uint32_t size;
    uint32_t size_max;

    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo);

    /* UEFI 启动: 固件(GOP)已配置好线性帧缓冲, 直接映射使用, 不再动 DISPI 寄存器 */
    const x86_platform_data_t *pd = x86_platform_data_of(sysinfo);
    if (pd->fb.phy_base != 0 && pd->fb.width > 0 && pd->fb.height > 0) {
        uint32_t fbsize = pd->fb.pitch * pd->fb.height;
        uint32_t fbsize_max = align_up(fbsize, 4096);
        fbinfo_reset();
        if (fbsize_max > X86_USER_FB_WINDOW) {
            return -1;                       /* 比窗口大: 拒绝, 不要压到内核 fb 窗口 */
        }
        _fbinfo.pointer = (void *)X86_USER_FB_VA;
        _fbinfo.size = fbsize;
        _fbinfo.size_max = fbsize_max;
        _fbinfo.width = pd->fb.width;
        _fbinfo.height = pd->fb.height;
        _fbinfo.vwidth = pd->fb.width;
        _fbinfo.vheight = pd->fb.height;
        _fbinfo.depth = pd->fb.bpp;
        _fbinfo.pitch = pd->fb.pitch;
        _fbinfo.xoffset = 0;
        _fbinfo.yoffset = 0;
        _fbinfo.dma_id = -1;
        _fbinfo.phy_base = pd->fb.phy_base;
        if (fb_map_scanout() != 0) {
            fbinfo_reset();
            return -1;
        }
        return 0;
    }

    if (w == 0) {
        w = X86_FB_DEF_W;
    }
    if (h == 0) {
        h = X86_FB_DEF_H;
    }
    if (dep != 16 && dep != 32) {
        dep = X86_FB_DEF_DEPTH;
    }

    bochs_id = bochs_read_reg(BOCHS_DISPI_INDEX_ID);
    if (bochs_id < BOCHS_DISPI_ID0 || bochs_id > BOCHS_DISPI_ID5) {
        return -1;
    }

    bochs_write_reg(BOCHS_DISPI_INDEX_ENABLE, BOCHS_DISPI_DISABLED);
    bochs_write_reg(BOCHS_DISPI_INDEX_BANK, 0);
    bochs_write_reg(BOCHS_DISPI_INDEX_XRES, (uint16_t)w);
    bochs_write_reg(BOCHS_DISPI_INDEX_YRES, (uint16_t)h);
    bochs_write_reg(BOCHS_DISPI_INDEX_BPP, (uint16_t)dep);
    bochs_write_reg(BOCHS_DISPI_INDEX_ENABLE,
            BOCHS_DISPI_ENABLED | BOCHS_DISPI_LFB_ENABLED | BOCHS_DISPI_NOCLEARMEM);
    bochs_write_reg(BOCHS_DISPI_INDEX_VIRT_WIDTH, (uint16_t)w);
    bochs_write_reg(BOCHS_DISPI_INDEX_X_OFFSET, 0);
    bochs_write_reg(BOCHS_DISPI_INDEX_Y_OFFSET, 0);

    w = bochs_read_reg(BOCHS_DISPI_INDEX_XRES);
    h = bochs_read_reg(BOCHS_DISPI_INDEX_YRES);
    dep = bochs_read_reg(BOCHS_DISPI_INDEX_BPP);
    vwidth = bochs_read_reg(BOCHS_DISPI_INDEX_VIRT_WIDTH);
    vheight = bochs_read_reg(BOCHS_DISPI_INDEX_VIRT_HEIGHT);
    xoffset = bochs_read_reg(BOCHS_DISPI_INDEX_X_OFFSET);
    yoffset = bochs_read_reg(BOCHS_DISPI_INDEX_Y_OFFSET);
    if (w == 0 || h == 0 || (dep != 16 && dep != 32)) {
        return -1;
    }
    if (vwidth == 0) {
        vwidth = w;
    }
    (void)vheight;

    video_mem_64k = bochs_read_reg(BOCHS_DISPI_INDEX_VIDEO_MEMORY_64K);
    size = w * h * (dep / 8);
    size_max = align_up(size, 4096);
    if (video_mem_64k != 0 && video_mem_64k != 0xFFFF) {
        uint32_t total_mem = (uint32_t)video_mem_64k << 16;
        if (total_mem < size) {
            return -1;
        }
    }

    find_display_bar0(&phy_base);
    fbinfo_reset();
    if (size_max > X86_USER_FB_WINDOW) {
        return -1;
    }
    _fbinfo.pointer = (void *)X86_USER_FB_VA;
    _fbinfo.size = size;
    _fbinfo.size_max = size_max;
    _fbinfo.width = w;
    _fbinfo.height = h;
    _fbinfo.vwidth = vwidth;
    _fbinfo.vheight = h;
    _fbinfo.depth = dep;
    _fbinfo.pitch = vwidth * (dep / 8);
    _fbinfo.xoffset = xoffset;
    _fbinfo.yoffset = yoffset;
    _fbinfo.dma_id = -1;
    _fbinfo.phy_base = phy_base;

    if (fb_map_scanout() != 0) {
        fbinfo_reset();
        return -1;
    }
    return 0;
}

/* Take over the already-running DCN35 HUBP0 scan-out plane for the linear
 * ARGB8888 framebuffer handed over by GOP.  The link, PHY and OTG timing stay
 * as the firmware left them; this programs the surface address, pitch and
 * pixel format from the driver and verifies the programmed state. */
int32_t bsp_fb_dcn_handoff(uint64_t fb_phys, uint32_t width, uint32_t height,
        uint32_t pitch, uint32_t bpp) {
    bsp_amdgpu_ip_t dce;
    void *disc;
    int32_t dsize, rc = -1;

    if (bpp != 32 || width == 0 || height == 0 || (pitch & 3u) != 0)
        return -1;
    uint32_t pitch_px = pitch / 4u;
    if (pitch_px < width || pitch_px > 0x3fffu || width > 0x3fffu ||
            height > 0x3fffu)
        return -1;
    if (bsp_amdgpu_init() != 0)
        return -2;
    /* GOP hands out the BAR0 CPU physical address; DCN surface registers take
     * the GPU MC address, which only coincides with BAR0 when firmware placed
     * BAR0 exactly at the VRAM GPU base. Large-memory BIOS relocates BAR0, so
     * translate back through the aperture base before programming the plane. */
    {
        uint64_t bar0 = bsp_amdgpu_fb_aperture_base();
        uint64_t vram_bytes = (uint64_t)bsp_amdgpu_vram_mb() << 20;
        if (bar0 != 0 && fb_phys >= bar0 &&
                (vram_bytes == 0 || fb_phys - bar0 < vram_bytes))
            fb_phys = BSP_AMDGPU_VRAM_MC_BASE + (fb_phys - bar0);
    }
    disc = malloc(BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if (disc == NULL)
        return -2;
    dsize = bsp_amdgpu_read_discovery(disc, BSP_AMDGPU_DISCOVERY_MAX_SIZE);
    if (dsize <= 0 ||
            bsp_amdgpu_discovery_ip(disc, (uint32_t)dsize, 0, 271, 0,
                    &dce) != 0 || dce.base_count < 4) {
        free(disc);
        return -3;
    }
    uint32_t db = bsp_amdgpu_ip_reg_base(&dce, 2);
    free(disc);
    uint32_t vpdim = bsp_amdgpu_rreg(db + 0x05eau);
    uint32_t otgctl = bsp_amdgpu_rreg(db + 0x1b43u);
    uint32_t tiling = bsp_amdgpu_rreg(db + 0x05e7u);
    uint32_t dpp_fmt = bsp_amdgpu_rreg(db + 0x0ccfu) & 0x7fu;
    if ((vpdim & 0x3fffu) != width || ((vpdim >> 16) & 0x3fffu) != height ||
            !(otgctl & 1u) || (tiling & 0x1fu) != 0 || dpp_fmt != 8u)
        return -4;

    uint32_t r_surcfg = db + 0x05e5u;
    uint32_t r_pitch = db + 0x0607u;
    uint32_t r_addr_hi = db + 0x060bu;
    uint32_t r_addr_lo = db + 0x060au;
    uint32_t r_flip = db + 0x061bu;
    uint32_t s_surcfg = bsp_amdgpu_rreg(r_surcfg);
    uint32_t s_pitch = bsp_amdgpu_rreg(r_pitch);
    uint32_t s_hi = bsp_amdgpu_rreg(r_addr_hi);
    uint32_t s_lo = bsp_amdgpu_rreg(r_addr_lo);
    uint32_t s_flip = bsp_amdgpu_rreg(r_flip);
    uint32_t surcfg = (s_surcfg & ~(0x7fu | 0x300u | 0x400u | 0x800u)) | 8u;
    uint32_t pitchv = pitch_px - 1u;

    bsp_amdgpu_wreg(r_flip, s_flip | 1u);
    bsp_amdgpu_wreg(r_surcfg, surcfg);
    bsp_amdgpu_wreg(r_pitch, pitchv);
    bsp_amdgpu_wreg(r_addr_hi, (uint32_t)((fb_phys >> 32) & 0xffffu));
    bsp_amdgpu_wreg(r_addr_lo, (uint32_t)fb_phys);
    bsp_amdgpu_wreg(r_flip, s_flip & ~1u);
    __sync_synchronize();
    for (int i = 0; i < 4; i++) {
        if (bsp_amdgpu_rreg(r_addr_lo) == (uint32_t)fb_phys &&
                bsp_amdgpu_rreg(r_addr_hi) ==
                    (uint32_t)((fb_phys >> 32) & 0xffffu) &&
                (bsp_amdgpu_rreg(r_surcfg) & 0x7fu) == 8u &&
                (bsp_amdgpu_rreg(r_pitch) & 0x3fffu) == pitchv) {
            rc = 0;
            break;
        }
        usleep(1000);
    }
    if (rc != 0) {
        bsp_amdgpu_wreg(r_flip, s_flip | 1u);
        bsp_amdgpu_wreg(r_surcfg, s_surcfg);
        bsp_amdgpu_wreg(r_pitch, s_pitch);
        bsp_amdgpu_wreg(r_addr_hi, s_hi);
        bsp_amdgpu_wreg(r_addr_lo, s_lo);
        bsp_amdgpu_wreg(r_flip, s_flip);
        __sync_synchronize();
    }
    return rc;
}
