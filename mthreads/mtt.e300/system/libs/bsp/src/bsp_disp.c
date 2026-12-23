#include <bsp/bsp_disp.h>
#include <ewoksys/dma.h>
#include <ewoksys/mmio.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

/* DPU0 (cfg_id 0x327) output path to physical DP port 3:
 * DC0 0x300000 -> DPTX0 0x508000 -> DP PHY0 0x514000.
 * U-Boot has already brought up the 1920x1080 DP link and DC0 timing on
 * this port before jumping to the kernel, so reuse that state and only
 * repoint the primary plane at the EwokOS framebuffer. */
#define DC0_OFF 0x300000u

#define FB_W 1920u
#define FB_H 1080u
#define FB_PITCH (FB_W * 4u)

/* DC0 interrupt status: bit1 is the display0 vblank latch (W1C). */
#define DC0_INTR_STATUS (DC0_OFF + 0x80008u)
#define DC0_VBLANK_BIT  0x2u

static volatile uint8_t* _regs;
static uint32_t* _fb[2];
static uint64_t _fb_pa[2];
static uint32_t _fb_pitch;
static int _front;
static int _back;
static int _inited;

static inline void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(_regs + off) = v;
    __asm__ volatile("dmb sy" ::: "memory");
}

static inline uint32_t rd32(uint32_t off) {
    uint32_t v = *(volatile uint32_t*)(uintptr_t)(_regs + off);
    __asm__ volatile("dmb sy" ::: "memory");
    return v;
}

static void plane_set_base(uint64_t pa) {
    wr32(DC0_OFF + 0x1802cu, (uint32_t)pa);
    wr32(DC0_OFF + 0x18030u, (uint32_t)(pa >> 32));
    wr32(DC0_OFF + 0x18000u, 1);
}

static void wait_vblank(void) {
    /* clear stale latch, then wait for the next vblank edge */
    wr32(DC0_INTR_STATUS, DC0_VBLANK_BIT);
    for (uint32_t i = 0; i < 2000000u; i++) {
        if (rd32(DC0_INTR_STATUS) & DC0_VBLANK_BIT) {
            wr32(DC0_INTR_STATUS, DC0_VBLANK_BIT);
            return;
        }
    }
}

int bsp_disp_init(void) {
    if (_inited)
        return 0;
    ewokos_addr_t base = mmio_map();
    if (base == 0)
        return -1;
    _regs = (volatile uint8_t*)(uintptr_t)base;

    uint32_t fb_size = FB_PITCH * FB_H;
    for (int i = 0; i < 2; i++) {
        ewokos_addr_t fb_va = dma_alloc(fb_size);
        if (fb_va == 0)
            return -1;
        _fb[i] = (uint32_t*)(uintptr_t)fb_va;
        _fb_pa[i] = (uint64_t)dma_phy_addr(fb_va);
        memset(_fb[i], 0, fb_size);
    }
    _fb_pitch = FB_PITCH;

    /* Update the primary plane geometry and base address while leaving
     * U-Boot's DC0 timing / DP0 link / PHY configuration intact. */
    plane_set_base(_fb_pa[0]);
    wr32(DC0_OFF + 0x18044u, FB_PITCH);
    wr32(DC0_OFF + 0x1805cu, (FB_H << 16) | FB_W);
    wr32(DC0_OFF + 0x1829cu, 0);
    wr32(DC0_OFF + 0x182a0u, (FB_H << 16) | FB_W);

    /* Latch the plane update. */
    wr32(DC0_OFF + 0x18000u, 1);
    usleep(10000);

    _front = 0;
    _back = 1;
    _inited = 1;
    return 0;
}

uint32_t* bsp_disp_fb(uint32_t* w, uint32_t* h, uint32_t* pitch) {
    if (!_inited)
        return NULL;
    if (w) *w = FB_W;
    if (h) *h = FB_H;
    if (pitch) *pitch = _fb_pitch;
    return _fb[_back];
}

uint64_t bsp_disp_fb_phys(void) {
    return _inited ? _fb_pa[_back] : 0;
}

void bsp_disp_present(void) {
    if (!_inited)
        return;
    int next = _back;
    __asm__ volatile("dmb sy" ::: "memory");
    wait_vblank();
    plane_set_base(_fb_pa[next]);
    _front = next;
    _back = 1 - next;
}
