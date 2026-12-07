/* SPDX-License-Identifier: Apache-2.0 */

#include <ewoksys/mmio.h>
#include <ewoksys/vdevice.h>
#include <string.h>

#include "a210_uart.h"

static volatile uint32_t* uart;

static int uart_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        void* buf, int size, off_t offset, void* data)
{
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)node;
    (void)offset;
    (void)data;

    uint8_t* bytes = buf;
    int read = 0;
    while (read < size && (uart[A210_UART_LSR] & A210_UART_LSR_DR))
        bytes[read++] = (uint8_t)uart[A210_UART_DATA];
    return read == 0 && size > 0 ? VFS_ERR_RETRY : read;
}

static int uart_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        const void* buf, int size, off_t offset, void* data)
{
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)node;
    (void)offset;
    (void)data;

    const uint8_t* bytes = buf;
    int written = 0;
    while (written < size) {
        uint8_t byte = bytes[written];
        if (byte == '\n' && !a210_uart_putc(uart, '\r'))
            break;
        if (!a210_uart_putc(uart, byte))
            break;
        ++written;
    }
    return written == 0 && size > 0 ? VFS_ERR_RETRY : written;
}

int main(int argc, char** argv)
{
    const char* path = argc > 1 ? argv[1] : "/dev/tty0";
    /* U-Boot has already set the UART's input clock and baud rate. */
    uart = (volatile uint32_t*)mmio_map();
    if (uart == NULL)
        return 1;

    vdevice_t dev = {0};
    strcpy(dev.desc, "a210_uart4");
    dev.read = uart_read;
    dev.write = uart_write;
    return device_run(&dev, path, FS_TYPE_CHAR, 0666, false);
}
