#ifndef QCOM8GEN3_BTUART_TEST_IO_H
#define QCOM8GEN3_BTUART_TEST_IO_H
#include <stdint.h>
static uint32_t hw_rd(uintptr_t base, unsigned offset);
static void hw_wr(uintptr_t base, unsigned offset, uint32_t value);
static int hw_map(uintptr_t va, uintptr_t pa, unsigned size);
static void hw_delay(unsigned us);
static uint64_t hw_time(void);
static int bt_fw_read(const char* name, uint8_t* buf, unsigned cap);
static int bt_wlan_ready(void);
/* trace-ring hooks: the host test runs single-threaded with no kernel,
 * so the IPC guard always succeeds and the clock is a plain counter. */
#define SYS_IPC_DISABLE 0
#define SYS_IPC_ENABLE 1
static int syscall0(int num) { (void)num; return 0; }
static uint64_t bt_test_ms;
static uint64_t kernel_tic_ms(int cpu) { (void)cpu; return bt_test_ms; }
#endif