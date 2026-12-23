#ifndef BSP_ETH_H
#define BSP_ETH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Polled RTL8139 (QEMU "-device rtl8139") Ethernet back end.
 *
 * Mirrors the role libarch_virt's virtio_net plays on machine.virt: a small
 * hardware-facing library the /dev/eth0 vdevice driver drives. No interrupts
 * are used -- the net driver's loop_step calls bsp_eth_poll() to reap the ring
 * exactly like the uhci host controller driver polls USB.
 */

/* Probe PCI, reset the chip and set up DMA rings. 0 on success, -1 if absent. */
int  bsp_eth_init(const char *backend);

/* Copy the 6-byte station address. 0 on success, -1 if not initialized. */
int  bsp_eth_read_mac(uint8_t mac[6]);

/* Drain the RX ring into the software frame queue and reap TX completions. */
void bsp_eth_poll(void);

/* Number of received frames buffered and ready to hand to netd. */
int  bsp_eth_pending_rx(void);

/* Non-zero when a TX descriptor is free to accept another frame. */
int  bsp_eth_can_write(void);

/* Pop one received frame into buf (up to size). Returns bytes, 0 if none. */
int  bsp_eth_read(void *buf, uint32_t size);

/* Queue one raw Ethernet frame for transmission. Returns size, 0 if busy. */
int  bsp_eth_write(const void *buf, uint32_t size);

/* Optional MSI-X RX interrupt hooks. devid is 0 when the active backend is
 * polled-only; a valid devid means the backend can ack/enable its RX IRQ. */
uint16_t bsp_eth_irq_devid(void);
uint32_t bsp_eth_irq_ack(void);
void     bsp_eth_irq_enable(int enable);

/* RTL8125/8168 (r8169-family) backend, selected by bsp_eth_init when no
 * rtl8139 is present.  Untested on hardware; PHY firmware may be needed. */
int  r8125_init(void);
int  r8125_read_mac(uint8_t mac[6]);
void r8125_poll(void);
int  r8125_pending_rx(void);
int  r8125_can_write(void);
int  r8125_read(void *buf, uint32_t size);
int  r8125_write(const void *buf, uint32_t size);
uint16_t r8125_irq_devid(void);
uint32_t r8125_irq_ack(void);
void     r8125_irq_enable(int enable);

/* Aquantia AQC113 (atlantic) 10G backend, selected by bsp_eth_init when no
 * rtl8139/RTL8125 is present.  Untested on hardware (no QEMU model). */
int  aqc113_init(void);
int  aqc113_read_mac(uint8_t mac[6]);
void aqc113_poll(void);
int  aqc113_pending_rx(void);
int  aqc113_can_write(void);
int  aqc113_read(void *buf, uint32_t size);
int  aqc113_write(const void *buf, uint32_t size);
int  aqc113_set_loopback(int mode);

#ifdef __cplusplus
}
#endif

#endif
