#ifndef BSP_AMDXDNA_MAILBOX_H
#define BSP_AMDXDNA_MAILBOX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* One service owns the channel; only one synchronous call may be outstanding. */
typedef struct {
    uintptr_t regs;
    uintptr_t sram;
    uint32_t reg_size;
    uint32_t sram_size;
    uint32_t tx_tail_reg;
    uint32_t tx_head_reg;
    uint32_t tx_buf;
    uint32_t tx_size;
    uint32_t rx_tail_reg;
    uint32_t rx_head_reg;
    uint32_t rx_buf;
    uint32_t rx_size;
    uint32_t tx_tail;
    uint32_t rx_head;
    uint8_t seq8;
    bool ready;
    bool bad;
} amdxdna_mailbox_t;

/* The descriptor uses the firmware's 16-u32 management channel ABI. */
int amdxdna_mailbox_init(amdxdna_mailbox_t *mb, uintptr_t regs,
        uint32_t reg_size, uintptr_t sram, uint32_t sram_size,
        const uint32_t descriptor[16]);
/* Device-relative register/SRAM offsets for a firmware-created context CQ pair. */
int amdxdna_mailbox_init_channel(amdxdna_mailbox_t *mb, uintptr_t regs,
        uint32_t reg_size, uintptr_t sram, uint32_t sram_size,
        uint32_t tx_tail_reg, uint32_t tx_head_reg,
        uint32_t tx_buf, uint32_t tx_size,
        uint32_t rx_tail_reg, uint32_t rx_head_reg,
        uint32_t rx_buf, uint32_t rx_size);

/* Sizes are bytes; errors poison the channel until hardware recovery. */
int amdxdna_mailbox_call(amdxdna_mailbox_t *mb, uint32_t opcode,
        const uint32_t *request, uint32_t request_size,
        uint32_t *response, uint32_t response_capacity);

#ifdef __cplusplus
}
#endif
#endif
