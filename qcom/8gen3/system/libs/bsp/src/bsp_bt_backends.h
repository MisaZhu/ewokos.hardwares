#ifndef QCOM8GEN3_BSP_BT_BACKENDS_H
#define QCOM8GEN3_BSP_BT_BACKENDS_H

/* Internal contract between the bsp_bt.c dispatcher and the two machine
 * backends.  The public bsp_bt hooks (bt/bsp_bt.h) are implemented once,
 * in bsp_bt.c, which routes to whichever transport the board actually
 * wires: the q8b variant carries the WCN6855 Bluetooth function on USB
 * (claimed by usbhostd, bsp_usbbt.c), the TW220 variant on the GENI UART.
 * Both backends keep the same semantics as the public contract. */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* USB backend (bsp_bt_usb.c): USBHCI IPC client of usbhostd. */
int  bsp_bt_usb_init(bool recovery);
void bsp_bt_usb_power_off(void);
int  bsp_bt_usb_send(uint8_t pkt_type, const uint8_t* data, size_t len);
int  bsp_bt_usb_recv(uint32_t timeout_ms);
int  bsp_bt_usb_wait_readable(uint32_t timeout_ms);
int  bsp_bt_usb_flush(void);
void bsp_bt_usb_firmware(const uint8_t** data, uint32_t* len);
void bsp_bt_usb_diag_str(char* buf, size_t size);
/* 1 when usbhostd reports a claimed QCA USB Bluetooth function.  This is
 * the board-variant probe: claimed means BT-on-USB, never touch the UART. */
int  bsp_bt_usb_claimed(void);

/* UART backend (bsp_bt_uart.c): GENI QUP0 SE2 direct register transport. */
int  bsp_bt_uart_init(bool recovery);
void bsp_bt_uart_power_off(void);
int  bsp_bt_uart_send(uint8_t pkt_type, const uint8_t* data, size_t len);
int  bsp_bt_uart_recv(uint32_t timeout_ms);
int  bsp_bt_uart_wait_readable(uint32_t timeout_ms);
int  bsp_bt_uart_flush(void);
void bsp_bt_uart_firmware(const uint8_t** data, uint32_t* len);
void bsp_bt_uart_diag_str(char* buf, size_t size);

#endif