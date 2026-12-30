#ifndef BSP_ADMAC_H
#define BSP_ADMAC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int bsp_admac_init(void);
int bsp_admac_tx_start(int ch, uint64_t buf_dva, uint32_t buf_len, uint32_t period_len);
int bsp_admac0_init(void);
int bsp_admac0_rx_start(int ch, uint64_t buf_dva, uint32_t buf_len, uint32_t period_len);
int bsp_admac0_rx_service(int ch);
void bsp_admac0_rx_stop(int ch);
int bsp_admac_rx_start(int ch, uint64_t buf_dva, uint32_t buf_len, uint32_t period_len);
void bsp_admac_tx_stop(int ch);
void bsp_admac_rx_stop(int ch);
int bsp_admac_tx_service(int ch);
uint32_t bsp_admac_tx_started_bits(void);
uint32_t bsp_admac_rx_started_bits(void);
uint32_t bsp_admac_chan_residue(int ch);

#ifdef __cplusplus
}
#endif

#endif
