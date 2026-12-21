#ifndef MTT_E300_BSP_QSPI_H
#define MTT_E300_BSP_QSPI_H

#include <stdint.h>

int32_t bsp_qspi_init(void);
int32_t bsp_qspi_read_id(uint8_t id[3]);
int32_t bsp_qspi_read(uint32_t addr, void* buf, uint32_t len);

#endif
