#ifndef BSP_SPMI_H
#define BSP_SPMI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int bsp_spmi_init(void);
int bsp_spmi_init_bus(int bus);
int bsp_spmi_cmd_bus(int bus, uint8_t usid, uint8_t opc);
int bsp_spmi_reg_read_bus(int bus, uint8_t usid, uint8_t addr5, uint8_t* val);
int bsp_spmi_reg_write_bus(int bus, uint8_t usid, uint8_t addr5, uint8_t val);
int bsp_spmi_reg_zero_write_bus(int bus, uint8_t usid, uint8_t data);
int bsp_spmi_ext_read_bus(int bus, uint8_t usid, uint8_t addr8, uint8_t* buf, uint32_t len);
int bsp_spmi_ext_write_bus(int bus, uint8_t usid, uint8_t addr8, const uint8_t* buf, uint32_t len);
int bsp_spmi_ext_readl_bus(int bus, uint8_t usid, uint16_t addr16, uint8_t* buf, uint32_t len);
int bsp_spmi_ext_writel_bus(int bus, uint8_t usid, uint16_t addr16, const uint8_t* buf, uint32_t len);
int bsp_spmi_cmd(uint8_t usid, uint8_t opc);
int bsp_spmi_reg_read(uint8_t usid, uint8_t addr5, uint8_t* val);
int bsp_spmi_reg_write(uint8_t usid, uint8_t addr5, uint8_t val);
int bsp_spmi_reg_zero_write(uint8_t usid, uint8_t data);
int bsp_spmi_ext_read(uint8_t usid, uint8_t addr8, uint8_t* buf, uint32_t len);
int bsp_spmi_ext_write(uint8_t usid, uint8_t addr8, const uint8_t* buf, uint32_t len);
int bsp_spmi_ext_readl(uint8_t usid, uint16_t addr16, uint8_t* buf, uint32_t len);
int bsp_spmi_ext_writel(uint8_t usid, uint16_t addr16, const uint8_t* buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif
