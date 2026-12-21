#include <dev/uart.h>
#include <stdint.h>
#include "hw_arch.h"

/*
 * Kernel console on uart7, the U-Boot / Linux ttyS0 16550-compatible port.
 * U-Boot leaves the port programmed (100MHz clock, 115200 8N1, pinmux and
 * FIFOs); the kernel never re-programs the baud rate to avoid diverging from
 * the firmware console state.
 */
int32_t uart_dev_init(uint32_t baud) {
    (void)baud;
    return 0;
}

int32_t uart_write(const void* data, uint32_t size) {
    mtt_e300_dbg_write((const char*)data, size);
    return (int32_t)size;
}
