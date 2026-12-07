#ifndef ORIN_BSP_ETH_H
#define ORIN_BSP_ETH_H

#include <stdint.h>

/* Realtek RTL8168 gigabit ethernet backend (PCIe C8, inherit-UEFI mode).
 * Same contract as the shared net glue (drivers/net) expects. */
int bsp_eth_init(void);
int bsp_eth_read_mac(uint8_t mac[6]);
void bsp_eth_poll(void);
int bsp_eth_pending_rx(void);
int bsp_eth_can_write(void);
int bsp_eth_read(void *buf, uint32_t size);
int bsp_eth_read_batch(void *buf, uint32_t size);
int bsp_eth_write(const void *buf, uint32_t size);
/* Tell the MAC to look at the descriptors queued by bsp_eth_write(). Each
 * kick is a PCIe MMIO write, so a caller that queues several frames in one go
 * should kick once at the end instead of paying it per frame. */
void bsp_eth_kick_tx(void);
void bsp_eth_stats(char *buf, uint32_t size);

#endif