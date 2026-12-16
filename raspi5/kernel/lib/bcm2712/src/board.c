#include <bcm2712/board.h>
#include <bcm2712_platform.h>
#include <bcm2712/mailbox.h>
#include <kernel/system.h>
#include <kstring.h>
#include <mm/mmu.h>
#include <stddef.h>

#define TAG_GET_BOARD_REVISION  0x00010002
#define TAG_GET_CLOCK_RATE      0x00030002
#define TAG_ALLOCATE_FB         0x00040001
#define CLOCK_ID_UART           2

static __attribute__((__aligned__(16))) uint32_t prop_buf[16];

/*
 * Run a property tag. Request words go into prop_buf[5..], the firmware
 * overwrites them with resp_words response words.
 */
static int prop_call(uint32_t tag, uint32_t req_words, uint32_t req_val, uint32_t resp_words) {
    uint32_t buf_words = req_words + resp_words;
    memset(prop_buf, 0, sizeof(prop_buf));
    prop_buf[0] = (5 + buf_words + 1) * 4;
    prop_buf[1] = 0;
    prop_buf[2] = tag;
    prop_buf[3] = buf_words * 4; /* value buffer size */
    prop_buf[4] = req_words * 4; /* request data size */
    prop_buf[5] = req_val;

    clear_cache((char*)prop_buf, (char*)prop_buf + sizeof(prop_buf));

    mail_message_t msg;
    memset(&msg, 0, sizeof(mail_message_t));
    msg.data = vc_bus_addr(prop_buf) >> 4;
    msg.channel = PROPERTY_CHANNEL;
    bcm2712_mailbox_call(&msg);

    clear_cache((char*)prop_buf, (char*)prop_buf + sizeof(prop_buf));

    if((prop_buf[1] & 0x80000000u) == 0)
        return -1; /* firmware did not respond */
    return 0;
}

static uint32_t bcm2712_revision(void) {
    if(prop_call(TAG_GET_BOARD_REVISION, 0, 0, 1) != 0)
        return 0;
    uint32_t revision = prop_buf[5];
    if((revision & (1u << 23)) == 0)
        return 0; /* old-style code, not a BCM2712 board */
    return revision;
}

uint32_t bcm2712_board(void) {
    uint32_t revision = bcm2712_revision();
    if(revision == 0)
        return PI5_UNKNOWN;

    /*
     * Decode the new-style bit fields (official revision-codes doc):
     * bits 4-11 = board type, bits 20-22 = memory size. Exact-code
     * matching missed real CM5 (type 0x18, e.g. c04180 = 4GB) and CM5
     * Lite (type 0x1a) boards: they fell to PI5_UNKNOWN, whose old
     * GET_ARM_MEMORY fallback only sees the ~1GB VPU-visible window
     * on BCM2712 and reported it as total RAM.
     */
    uint32_t type = (revision >> 4) & 0xff;
    uint32_t mem = (revision >> 20) & 0x7;

    switch(type) {
        case 0x17: /* Pi 5 */
            switch(mem) {
                case 2: return PI5_1G;
                case 3: return PI5_2G;
                case 4: return PI5_4G;
                case 5: return PI5_8G;
                case 6: return PI5_16G;
            }
            break;
        case 0x18: /* CM5 */
        case 0x1a: /* CM5 Lite */
            switch(mem) {
                case 2: return PI5_CM5_1G;
                case 3: return PI5_CM5_2G;
                case 4: return PI5_CM5_4G;
                case 5: return PI5_CM5_8G;
                case 6: return PI5_CM5_16G;
            }
            break;
        case 0x19: /* Pi 500 (8GB) / 500+ (16GB) */
            return (mem == 6) ? PI5_PI500_16G : PI5_PI500;
    }
    return PI5_UNKNOWN;
}

/*
 * The new-style board revision code has no SoC-stepping field. The
 * combination of PCB revision (bits 0-3), board type (bits 4-11) and memory
 * size (bits 20-22) separates the steppings (Raspberry Pi revision-code
 * table + PCN "Raspberry Pi 5B Rev 4 PCB": model 1.1 / PCB rev >= 1 supports
 * D0; the 1GB/2GB/16GB Pi 5, CM5, CM5 Lite and Pi 500 shipped on D0 (the
 * 1GB model uses D0 per the official 2025-12 announcement); only the
 * 4GB/8GB Pi 5 rev 1.0 boards are C (C0/C1)).
 */
uint32_t bcm2712_stepping(void) {
    uint32_t revision = bcm2712_revision();
    if(revision == 0)
        return BCM2712_STEP_UNKNOWN;

    uint32_t type = (revision >> 4) & 0xff;
    uint32_t mem = (revision >> 20) & 0x7;
    uint32_t pcb = revision & 0xf;

    if(pcb >= 1)
        return BCM2712_STEP_D0;
    if(type == 0x18 || type == 0x1a || type == 0x19) /* CM5, CM5 Lite, Pi 500 */
        return BCM2712_STEP_D0;
    if(type == 0x17) {                                 /* Pi 5 */
        if(mem == 2 || mem == 3 || mem == 6)           /* 1GB, 2GB, 16GB */
            return BCM2712_STEP_D0;
        if(mem == 4 || mem == 5)                       /* 4GB, 8GB */
            return BCM2712_STEP_C;
    }
    return BCM2712_STEP_UNKNOWN;
}

uint32_t bcm2712_uart_clock(void) {
    if(prop_call(TAG_GET_CLOCK_RATE, 1, CLOCK_ID_UART, 1) != 0)
        return 0;
    return prop_buf[6]; /* prop_buf[5] = clock id, prop_buf[6] = rate */
}

/*
 * Query the firmware's existing boot framebuffer. Returns the ARM
 * physical base address (bus alias bits stripped) and fills in the
 * size. Returns 0 if the firmware doesn't answer.
 */
ewokos_addr_t bcm2712_fb_query(uint32_t *size) {
    if (size == NULL)
        return 0;

    /*
     * ALLOCATE_BUFFER with 0 request bytes = query existing, don't
     * allocate. Response: prop_buf[5] = bus address, prop_buf[6] =
     * size.
     */
    if (prop_call(TAG_ALLOCATE_FB, 0, 0, 2) != 0) {
        *size = 0;
        return 0;
    }

    *size = prop_buf[6];
    /* Strip VC bus alias bits to get the ARM physical address */
    return (ewokos_addr_t)(prop_buf[5] & 0x3FFFFFFFu);
}
