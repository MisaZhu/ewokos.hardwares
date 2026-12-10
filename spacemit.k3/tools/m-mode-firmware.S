#define UART_BASE      0xd4017000
#define UART_LSR       (UART_BASE + (5 << 2))
#define UART_RBR       (UART_BASE + (0 << 2))
#define ACLINT_BASE    0xf1810000
#define MTIMECMP_BASE  (ACLINT_BASE + 0x4000)
#define MAPLIC_BASE    0xf1800000
#define SIMSIC_BASE    0xe0400000
#define HSM_BASE       0xc0800000
#define HSM_STATE      (HSM_BASE + 0x000)
#define HSM_ENTRY      (HSM_BASE + 0x100)
#define HSM_OPAQUE     (HSM_BASE + 0x200)
#define HART_MAX       8
#define HART_STARTED   0
#define HART_STOPPED   1
#define HART_START_PENDING 2
#define KERNEL_ENTRY   0x104000000
#define FDT_ADDR       0x138000000
#define SBI_EXT_BASE   0x10
#define SBI_EXT_TIME   0x54494d45
#define SBI_EXT_HSM    0x48534d
#define SBI_EXT_SRST   0x53525354

.section .text
.global _start
_start:
    csrr s0, mhartid
    mv tp, s0
    la t0, trap_handler
    csrw mtvec, t0

    li t0, -1
    csrw pmpaddr0, t0
    li t0, 0x1f
    csrw pmpcfg0, t0

    li t0, 0xfdff
    csrw medeleg, t0
    li t0, 0x222
    csrw mideleg, t0
    li t0, 7
    csrw mcounteren, t0
    li t0, 1
    slli t0, t0, 63
    csrs 0x30a, t0
    li t0, 7
    slli t0, t0, 58
    csrw 0x30c, t0
    csrw 0x308, zero
    li t0, 8
    csrs mie, t0

    bnez s0, secondary_init

    li t0, UART_BASE
    li t1, 0x03
    sw t1, 4 << 2(t0)
    li t1, 0x07
    sw t1, 2 << 2(t0)
    sw zero, 1 << 2(t0)

    li t0, MAPLIC_BASE
    li t1, 0x400
    sw t1, 0xa8(t0)
    li t1, 0x1bc8
    add t1, t0, t1
    li t2, SIMSIC_BASE
    srli t2, t2, 12
    sw t2, 0(t1)
    li t1, 0x1bcc
    add t1, t0, t1
    li t2, 0x80000000
    sw t2, 0(t1)

    li t0, HSM_STATE
    li t1, HART_MAX
    li t2, HART_STOPPED
1:
    sb t2, 0(t0)
    addi t0, t0, 1
    addi t1, t1, -1
    bnez t1, 1b
    addi t0, t0, -HART_MAX
    sb zero, 0(t0)

    la t1, banner
    call puts

    li t1, -1
    la t2, MTIMECMP_BASE
    sw t1, 0(t2)
    sw t1, 4(t2)

    li a0, 0
    li a1, FDT_ADDR
    li t0, 0x808
    csrw mstatus, t0
    li t0, KERNEL_ENTRY
    csrw mepc, t0
    mret

secondary_init:
    slli t0, s0, 3
    la t1, MTIMECMP_BASE
    add t1, t1, t0
    li t2, -1
    sw t2, 0(t1)
    sw t2, 4(t1)
    li t0, 8
    csrs mie, t0
    csrs mstatus, t0
secondary_wait:
    wfi
    j secondary_wait

puts:
    lbu t2, 0(t1)
    beqz t2, puts_done
1:
    li t3, UART_LSR
    lw t4, 0(t3)
    andi t4, t4, 0x20
    beqz t4, 1b
    li t3, UART_RBR
    sw t2, 0(t3)
    addi t1, t1, 1
    j puts
puts_done:
    ret

trap_handler:
    csrr t0, mcause
    andi t0, t0, 0x7ff
    li t1, 3
    beq t0, t1, machine_swi
    li t1, 7
    beq t0, t1, timer_trap
    li t1, 9
    beq t0, t1, supervisor_ecall
    li t1, 11
    beq t0, t1, stop
mret:
    mret

machine_swi:
    csrr t1, mhartid
    slli t2, t1, 2
    li t3, ACLINT_BASE
    add t3, t3, t2
    sw zero, 0(t3)

    la t4, HSM_STATE
    add t4, t4, t1
    lbu t5, 0(t4)
    li t6, HART_START_PENDING
    beq t5, t6, start_secondary
    li t6, HART_STARTED
    bne t5, t6, mret
    li t0, 2
    csrs sip, t0
    mret

start_secondary:
    sb zero, 0(t4)
    slli t2, t1, 3
    la t3, HSM_ENTRY
    add t3, t3, t2
    ld t3, 0(t3)
    la t4, HSM_OPAQUE
    add t4, t4, t2
    ld a1, 0(t4)
    mv a0, t1
    mv tp, t1
    csrw mepc, t3
    li t0, 0x808
    csrw mstatus, t0
    mret

timer_trap:
    csrr t1, mhartid
    slli t1, t1, 3
    la t2, MTIMECMP_BASE
    add t2, t2, t1
    li t3, -1
    sw t3, 0(t2)
    sw t3, 4(t2)
    li t1, 0x20
    csrs mip, t1
    mret

supervisor_ecall:
    csrr t0, mepc
    addi t0, t0, 4
    csrw mepc, t0
    li t0, SBI_EXT_BASE
    beq a7, t0, sbi_base
    li t0, SBI_EXT_TIME
    beq a7, t0, sbi_timer
    li t0, 0
    beq a7, t0, sbi_timer
    li t0, 1
    beq a7, t0, sbi_putchar
    li t0, 2
    beq a7, t0, sbi_getchar
    li t0, 3
    beq a7, t0, sbi_clear_ipi
    li t0, 4
    beq a7, t0, sbi_send_ipi
    li t0, 8
    beq a7, t0, stop
    li t0, SBI_EXT_HSM
    beq a7, t0, sbi_hsm
    li t0, SBI_EXT_SRST
    beq a7, t0, stop
    li a0, -2
    li a1, 0
    mret

sbi_base:
    li t0, 3
    beq a6, t0, sbi_probe
    li a0, 0
    li a1, 2
    mret

sbi_probe:
    li t0, SBI_EXT_HSM
    beq a0, t0, sbi_probe_yes
    li t0, SBI_EXT_TIME
    beq a0, t0, sbi_probe_yes
    li a0, 0
    li a1, 0
    mret
sbi_probe_yes:
    li a0, 0
    li a1, 1
    mret

sbi_hsm:
    li t0, 0
    beq a6, t0, sbi_hart_start
    li t0, 1
    beq a6, t0, sbi_hart_stop
    li t0, 2
    beq a6, t0, sbi_hart_status
    li a0, -2
    li a1, 0
    mret

sbi_hart_start:
    li t0, HART_MAX
    bgeu a0, t0, sbi_invalid
    la t0, HSM_STATE
    add t0, t0, a0
    lbu t1, 0(t0)
    li t2, HART_STOPPED
    bne t1, t2, sbi_invalid
    slli t1, a0, 3
    la t2, HSM_ENTRY
    add t2, t2, t1
    sd a1, 0(t2)
    la t2, HSM_OPAQUE
    add t2, t2, t1
    sd a2, 0(t2)
    li t1, HART_START_PENDING
    sb t1, 0(t0)
    fence
    slli t1, a0, 2
    li t2, ACLINT_BASE
    add t2, t2, t1
    li t1, 1
    sw t1, 0(t2)
    li a0, 0
    li a1, 0
    mret

sbi_hart_stop:
    csrr t0, mhartid
    la t1, HSM_STATE
    add t1, t1, t0
    li t2, HART_STOPPED
    sb t2, 0(t1)
    li a0, 0
    li a1, 0
    wfi
    j sbi_hart_stop

sbi_hart_status:
    li t0, HART_MAX
    bgeu a0, t0, sbi_invalid
    la t0, HSM_STATE
    add t0, t0, a0
    lbu a1, 0(t0)
    li a0, 0
    mret

sbi_invalid:
    li a0, -3
    li a1, 0
    mret

sbi_send_ipi:
    lw t1, 0(a0)
    li t2, 0
    li t3, ACLINT_BASE
1:
    andi t4, t1, 1
    beqz t4, 2f
    slli t5, t2, 2
    add t5, t3, t5
    li t6, 1
    sw t6, 0(t5)
2:
    srli t1, t1, 1
    addi t2, t2, 1
    li t4, HART_MAX
    blt t2, t4, 1b
    li a0, 0
    li a1, 0
    mret

sbi_clear_ipi:
    csrr t0, mhartid
    slli t0, t0, 2
    li t1, ACLINT_BASE
    add t1, t1, t0
    sw zero, 0(t1)
    li t1, 2
    csrc sip, t1
    li a0, 0
    li a1, 0
    mret

sbi_timer:
    li a0, 0
    li a1, 0
    mret

sbi_putchar:
1:
    li t2, UART_LSR
    lw t3, 0(t2)
    andi t3, t3, 0x20
    beqz t3, 1b
    li t2, UART_RBR
    sw a0, 0(t2)
    li a0, 0
    li a1, 0
    mret

sbi_getchar:
    li t2, UART_LSR
    lw t3, 0(t2)
    andi t3, t3, 0x01
    beqz t3, no_char
    li t2, UART_RBR
    lw a0, 0(t2)
    li a1, 0
    mret
no_char:
    li a0, -1
    li a1, 0
    mret

stop:
    wfi
    j stop

.section .rodata
banner:
    .asciz "[K3-QEMU] M-mode SBI firmware ready (HSM)\n"
