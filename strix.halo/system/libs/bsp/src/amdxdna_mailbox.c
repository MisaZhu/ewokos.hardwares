#include <bsp/amdxdna_mailbox.h>
#include <ewoksys/mmio.h>
#include <unistd.h>
#include <time.h>

#define REG_NPU_BASE  0x03000000u
#define SRAM_NPU_BASE 0x03600000u
#define DESCRIPTOR_MAGIC 0x55504e5fu
#define TOMBSTONE 0xdeadfaceu
#define MSG_MAGIC 0x1d000000u
#define HEADER_SIZE 16u
#define BODY_MAX 2047u
#define POLL_US 1000u
#define TX_TIMEOUT_US 1000000u
#define RX_TIMEOUT_US 5000000u

static int fail(amdxdna_mailbox_t *mb) {
    if (mb) {
        mb->bad = true;
        mb->ready = false;
    }
    return -1;
}

static bool fits(uint32_t offset, uint32_t size, uint32_t limit) {
    return !(offset & 3u) && offset <= limit && size <= limit - offset;
}

static bool pointer_ok(uint32_t ptr, uint32_t size) {
    return !(ptr & 3u) && ptr <= size;
}

static bool mapping_ok(uintptr_t base, uint32_t size) {
    return base && !(base & 3u) && size && !(size & 3u) &&
        (uintptr_t)(size - 1u) <= (uintptr_t)-1 - base;
}

static bool ring_ok(uint32_t size) {
    return size >= 40u && !(size & (size - 1u));
}

static bool convert(uint32_t addr, uint32_t base, uint32_t size,
        uint32_t limit, uint32_t *offset) {
    if (addr < base || !fits(addr - base, size, limit))
        return false;
    *offset = addr - base;
    return true;
}

static int mailbox_setup(amdxdna_mailbox_t *mb, uintptr_t regs,
        uint32_t reg_size, uintptr_t sram, uint32_t sram_size,
        uint32_t tx_tail_reg, uint32_t tx_head_reg,
        uint32_t tx_buf, uint32_t tx_size,
        uint32_t rx_tail_reg, uint32_t rx_head_reg,
        uint32_t rx_buf, uint32_t rx_size) {
    uint32_t reg_offsets[5];
    uint32_t tx_head, rx_tail;
    unsigned int i, j;

    if (!mb)
        return -1;
    *mb = (amdxdna_mailbox_t){0};
    mb->bad = true;
    if (!mapping_ok(regs, reg_size) || !mapping_ok(sram, sram_size) ||
            !ring_ok(tx_size) || !ring_ok(rx_size) ||
            (tx_tail_reg & 3u) || (tx_head_reg & 3u) ||
            (rx_tail_reg & 3u) || (rx_head_reg & 3u) ||
            !fits(tx_tail_reg, 4u, reg_size) ||
            !fits(tx_head_reg, 4u, reg_size) ||
            !fits(rx_tail_reg, 4u, reg_size) ||
            !fits(rx_head_reg, 8u, reg_size) ||
            !fits(tx_buf, tx_size, sram_size) ||
            !fits(rx_buf, rx_size, sram_size))
        return -1;

    mb->regs = regs;
    mb->reg_size = reg_size;
    mb->sram = sram;
    mb->sram_size = sram_size;
    mb->tx_tail_reg = tx_tail_reg;
    mb->tx_head_reg = tx_head_reg;
    mb->tx_buf = tx_buf;
    mb->tx_size = tx_size;
    mb->rx_tail_reg = rx_tail_reg;
    mb->rx_head_reg = rx_head_reg;
    mb->rx_buf = rx_buf;
    mb->rx_size = rx_size;

    /* Reject aliases: an ACK must not destroy another pointer or ring. */
    reg_offsets[0] = mb->tx_tail_reg;
    reg_offsets[1] = mb->tx_head_reg;
    reg_offsets[2] = mb->rx_tail_reg;
    reg_offsets[3] = mb->rx_head_reg;
    reg_offsets[4] = mb->rx_head_reg + 4u;
    for (i = 0; i < 5; ++i)
        for (j = i + 1; j < 5; ++j)
            if (reg_offsets[i] == reg_offsets[j])
                return -1;
    if (mb->tx_buf < mb->rx_buf + mb->rx_size &&
            mb->rx_buf < mb->tx_buf + mb->tx_size)
        return -1;

    mb->tx_tail = get32(regs + mb->tx_tail_reg);
    tx_head = get32(regs + mb->tx_head_reg);
    mb->rx_head = get32(regs + mb->rx_head_reg);
    rx_tail = get32(regs + mb->rx_tail_reg);
    if (!pointer_ok(mb->tx_tail, mb->tx_size) ||
            !pointer_ok(tx_head, mb->tx_size) ||
            !pointer_ok(mb->rx_head, mb->rx_size) ||
            !pointer_ok(rx_tail, mb->rx_size))
        return -1;
    mb->bad = false;
    mb->ready = true;
    return 0;
}

int amdxdna_mailbox_init(amdxdna_mailbox_t *mb, uintptr_t regs,
        uint32_t reg_size, uintptr_t sram, uint32_t sram_size,
        const uint32_t descriptor[16]) {
    uint32_t tx_tail_reg, tx_head_reg, tx_buf;
    uint32_t rx_tail_reg, rx_head_reg, rx_buf;

    if (!mb)
        return -1;
    *mb = (amdxdna_mailbox_t){0};
    mb->bad = true;
    if (!descriptor || ((uintptr_t)descriptor & 3u) ||
            !mapping_ok(regs, reg_size) || !mapping_ok(sram, sram_size) ||
            descriptor[8] != DESCRIPTOR_MAGIC ||
            !((descriptor[10] == 6u && descriptor[11] >= 12u) ||
              descriptor[10] == 7u) ||
            !ring_ok(descriptor[3]) || !ring_ok(descriptor[7]))
        return -1;
    if (!convert(descriptor[0], REG_NPU_BASE, 4, reg_size, &tx_tail_reg) ||
            !convert(descriptor[1], REG_NPU_BASE, 4, reg_size, &tx_head_reg) ||
            !convert(descriptor[2], SRAM_NPU_BASE, descriptor[3], sram_size, &tx_buf) ||
            !convert(descriptor[4], REG_NPU_BASE, 4, reg_size, &rx_tail_reg) ||
            !convert(descriptor[5], REG_NPU_BASE, 8, reg_size, &rx_head_reg) ||
            !convert(descriptor[6], SRAM_NPU_BASE, descriptor[7], sram_size, &rx_buf))
        return -1;
    return mailbox_setup(mb, regs, reg_size, sram, sram_size,
            tx_tail_reg, tx_head_reg, tx_buf, descriptor[3],
            rx_tail_reg, rx_head_reg, rx_buf, descriptor[7]);
}

int amdxdna_mailbox_init_channel(amdxdna_mailbox_t *mb, uintptr_t regs,
        uint32_t reg_size, uintptr_t sram, uint32_t sram_size,
        uint32_t tx_tail_reg, uint32_t tx_head_reg,
        uint32_t tx_buf, uint32_t tx_size,
        uint32_t rx_tail_reg, uint32_t rx_head_reg,
        uint32_t rx_buf, uint32_t rx_size) {
    return mailbox_setup(mb, regs, reg_size, sram, sram_size,
            tx_tail_reg, tx_head_reg, tx_buf, tx_size,
            rx_tail_reg, rx_head_reg, rx_buf, rx_size);
}

static int now_us(uint64_t *now) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) || ts.tv_sec < 0 ||
            ts.tv_nsec < 0 || ts.tv_nsec >= 1000000000L)
        return -1;
    *now = (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
    return 0;
}

static bool in_time(uint64_t start, uint32_t timeout) {
    uint64_t now;
    return !now_us(&now) && now >= start && now - start < timeout;
}

static void set_rx_head(amdxdna_mailbox_t *mb, uint32_t head) {
    /* Complete all SRAM reads before permitting firmware to reuse them. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    put32(mb->regs + mb->rx_head_reg, head);
    mb->rx_head = head;
}

static uint32_t ack_and_tail(amdxdna_mailbox_t *mb) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    put32(mb->regs + mb->rx_head_reg + 4u, 0);
    /* Re-read the producer after ACK, including responses arriving at ACK. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return get32(mb->regs + mb->rx_tail_reg);
}

int amdxdna_mailbox_call(amdxdna_mailbox_t *mb, uint32_t opcode,
        const uint32_t *request, uint32_t request_size,
        uint32_t *response, uint32_t response_capacity) {
    uint32_t tail, head, pkg_size, id, i, available, size;
    uintptr_t addr;
    uint64_t start;
    bool wrapped = false;

    if (!mb || !mb->ready || mb->bad)
        return -1;
    if (!request || ((uintptr_t)request & 3u) || !request_size ||
            (request_size & 3u) || request_size > BODY_MAX ||
            request[0] == TOMBSTONE || !response ||
            ((uintptr_t)response & 3u) ||
            !pointer_ok(mb->tx_tail, mb->tx_size) ||
            !pointer_ok(mb->rx_head, mb->rx_size))
        return fail(mb);
    pkg_size = HEADER_SIZE + request_size;
    /* Unlike upstream's <= ring check, leave space for the wrap sentinel. */
    if (pkg_size > mb->tx_size - 4u)
        return fail(mb);

    /* No unsolicited/late response may be mistaken for a fresh sequence ID. */
    tail = get32(mb->regs + mb->rx_tail_reg);
    if (!pointer_ok(tail, mb->rx_size))
        return fail(mb);
    /* size/0 are the two representations of an empty ring at its end. */
    if (mb->rx_head == mb->rx_size && tail == 0) {
        set_rx_head(mb, 0);
        tail = ack_and_tail(mb);
    }
    if (!pointer_ok(tail, mb->rx_size) || tail != mb->rx_head)
        return fail(mb);
    if (now_us(&start))
        return fail(mb);
    tail = mb->tx_tail;
    for (;;) {
        if (!in_time(start, TX_TIMEOUT_US))
            return fail(mb);
        head = get32(mb->regs + mb->tx_head_reg);
        if (!pointer_ok(head, mb->tx_size))
            return fail(mb);
        if (!wrapped && tail >= head &&
                (tail > mb->tx_size - 4u || pkg_size > mb->tx_size - 4u - tail)) {
            /* The ring_size endpoint cannot hold a tombstone. */
            if (tail < mb->tx_size)
                put32(mb->sram + mb->tx_buf + tail, TOMBSTONE);
            tail = 0;
            wrapped = true;
        }
        /* A wrapped head==0 is not free space. */
        if ((wrapped && pkg_size < head) ||
                (!wrapped && (tail >= head || pkg_size < head - tail)))
            break;
        if (usleep(POLL_US))
            return fail(mb);
    }

    id = MSG_MAGIC | mb->seq8;
    addr = mb->sram + mb->tx_buf + tail;
    put32(addr, request_size);
    put32(addr + 4u, (1u << 16) | request_size);
    put32(addr + 8u, id);
    put32(addr + 12u, opcode);
    for (i = 0; i < request_size; i += 4u)
        put32(addr + HEADER_SIZE + i, request[i / 4u]);
    /* Publish the entire little-endian frame before its producer pointer. */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    mb->tx_tail = tail + pkg_size;
    put32(mb->regs + mb->tx_tail_reg, mb->tx_tail);
    mb->seq8 = (uint8_t)(mb->seq8 + 1u);

    if (now_us(&start))
        return fail(mb);
    for (;;) {
        if (!in_time(start, RX_TIMEOUT_US))
            return fail(mb);
        tail = get32(mb->regs + mb->rx_tail_reg);
        if (!pointer_ok(tail, mb->rx_size))
            return fail(mb);
        head = mb->rx_head;
        if (tail == head) {
            if (usleep(POLL_US))
                return fail(mb);
            continue;
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (head == mb->rx_size) {
            set_rx_head(mb, 0);
            tail = ack_and_tail(mb);
            if (!pointer_ok(tail, mb->rx_size))
                return fail(mb);
            continue;
        }
        addr = mb->sram + mb->rx_buf + head;
        size = get32(addr);
        if (size == TOMBSTONE) {
            if (head < tail)
                return fail(mb);
            set_rx_head(mb, 0);
            tail = ack_and_tail(mb);
            if (!pointer_ok(tail, mb->rx_size))
                return fail(mb);
            continue;
        }
        /* The producer pointer publishes a whole contiguous frame. */
        available = head < tail ? tail - head : mb->rx_size - head;
        if (available < HEADER_SIZE || !size || (size & 3u) || size > BODY_MAX ||
                HEADER_SIZE + size > available ||
                HEADER_SIZE + size > mb->rx_size - head)
            return fail(mb);
        if (get32(addr + 4u) != ((1u << 16) | size) ||
                get32(addr + 8u) != id || get32(addr + 12u) != opcode ||
                size > response_capacity)
            return fail(mb);
        for (i = 0; i < size; i += 4u)
            response[i / 4u] = get32(addr + HEADER_SIZE + i);
        set_rx_head(mb, head + HEADER_SIZE + size);
        tail = ack_and_tail(mb);
        if (mb->rx_head == mb->rx_size && tail == 0) {
            set_rx_head(mb, 0);
            tail = ack_and_tail(mb);
        }
        /* An extra response violates the single-outstanding-call invariant. */
        if (!pointer_ok(tail, mb->rx_size) || tail != mb->rx_head)
            return fail(mb);
        return (int)size;
    }
}
