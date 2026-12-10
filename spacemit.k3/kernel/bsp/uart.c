#include <dev/uart.h>
#include <kernel/hw_info.h>
#include <kprintf.h>
#include <mm/mmu.h>
#include <csr.h>
#include <sbi.h>

#define UART0 (_sys_info.mmio.v_base)
#define UART_RBR (UART0 + (0 << 2))
#define UART_IER (UART0 + (1 << 2))
#define UART_LSR (UART0 + (5 << 2))
#define UART_THR (UART0 + (0 << 2))
#define UART_LSR_THRE 0x20
#define UART_LSR_DR 0x01

#define UART_MCR (UART0 + (4 << 2))
#define UART_MCR_AFE 0x20
#define UART_MCR_OUT2 0x08

extern void k3_early_puts(const char *s);
extern void k3_early_hex(uint64_t value);
/* 按 dtb 打开 UART0 的三路时钟(Linux drivers/clk/spacemit/ccu-k3.c):
   APBC_UART0_CLK_RST = 0xd4015000 + 0x00  bit0=uart0_bus_clk, bit1=uart0_clk (写 1 使能)
   MPMU_ACGR          = 0xd4050000 + 0x1024 bit1=slow_uart         (写 1 使能)
   门控语义见 ccu_mix.c:无 CCU_GATE_INVERT_FLAG 时写 1 使能。 */
void k3_uart_clock_enable(void) {
    volatile uint32_t *apbc = (volatile uint32_t *)(uintptr_t)0xd4015000ULL;
    volatile uint32_t *mpmu = (volatile uint32_t *)(uintptr_t)0xd4051024ULL;
    uint32_t a0 = *apbc, m0 = *mpmu;
    *apbc = a0 | 0x3U;      /* 不动 bit2(复位)与 bits[6:4](mux) */
    *mpmu = m0 | 0x2U;
    k3_early_puts("[K3] uart clk apbc ");
    k3_early_hex((uint64_t)a0);
    k3_early_puts("->");
    k3_early_hex((uint64_t)(*apbc));
    k3_early_puts(" mpmu ");
    k3_early_hex((uint64_t)m0);
    k3_early_puts("->");
    k3_early_hex((uint64_t)(*mpmu));
    k3_early_puts("\n");
}

int32_t uart_dev_init(uint32_t baud) {
    (void)baud;
    /* 时钟在 _boot_start(MMU 打开之前)用物理地址打开,见 start.c */
    return 0;
}


void k3_uart_irq_enable(void) {
    /* 这颗 UART 是 PXA 风格:IER 高位里有 UART_IER_UUE(0x40)=UART Unit Enable,
       直接写 0x01 会把 UUE 冲掉,UART 单元被关闭,发送立刻停住。
       必须读-改-写,只动 8250 的低 4 位。 */
    put32(UART_IER, (get32(UART_IER) & ~0x0fU) | 0x01U);
    /* 8250 风格 UART 的 MCR.OUT2(bit3) 是中断输出的总门控:
       不置位时 UART 内部有中断(IIR 可见)但中断线不会送到 APLIC。 */
    put32(UART_MCR, get32(UART_MCR) | UART_MCR_OUT2);
}

/* 开 RX 中断后清空 RX FIFO:残留数据会让中断线一直挂着,实测会把 UART 发送拖死 */
void k3_uart_drain_rx(void) {
    uint32_t guard = 0;
    while((get32(UART_LSR) & UART_LSR_DR) != 0 && guard++ < 4096)
        (void)get32(UART_RBR);
}

void k3_uart_irq_disable(void) {
    put32(UART_IER, get32(UART_IER) & ~0x0fU);
}

void k3_uart_irq(void) {
    while((get32(UART_LSR) & UART_LSR_DR) != 0) {
        uint8_t c = (uint8_t)get32(UART_RBR);
        uart_write(&c, 1);
        printf("[K3] uart rx=0x%02x\n", c);
    }
}

int32_t uart_write(const void *data, uint32_t size) {
    const uint8_t *bytes = data;
    for(uint32_t i = 0; i < size; i++) {
        uint32_t guard = 0;
        while((get32(UART_LSR) & UART_LSR_THRE) == 0) {
            if(++guard >= 0x200000U) {
                sbi_srst_reset(SBI_SRST_RESET_TYPE_COLD_REBOOT,
                               SBI_SRST_RESET_REASON_SYS_FAILURE);
                while(1)
                    ;
            }
        }
        put32(UART_THR, bytes[i]);
        /* 调试串口是 Pico 软 UART,接收端缓冲很小:每字节后留 100us,
           否则输出量一大就会失步(实测表现为串口停在半行)。 */
        uint64_t t0 = csr_read(CSR_TIME);
        while(csr_read(CSR_TIME) - t0 < 2400ULL)
            ;
    }
    return (int32_t)size;
}

/* 诊断:用控制台同一套(虚拟设备映射)寄存器轮询 RX */
void k3_uart_poll_rx(uint32_t ms) {
    uint64_t t0 = csr_read(CSR_TIME);
    uint64_t ticks = (uint64_t)ms * 24000ULL;
    uint64_t next = 0;
    k3_early_puts("[K3] rx poll start\n");
    while(csr_read(CSR_TIME) - t0 < ticks) {
        uint64_t el = csr_read(CSR_TIME) - t0;
        uint32_t lsr = get32(UART_LSR);
        if((lsr & UART_LSR_DR) != 0) {
            uint32_t c = get32(UART_RBR);
            k3_early_puts("[K3] polled rx=");
            k3_early_hex((uint64_t)c);
            k3_early_puts(" lsr=");
            k3_early_hex((uint64_t)lsr);
            k3_early_puts("\n");
        }
        (void)next;
    }
    k3_early_puts("[K3] rx poll done\n");
}
