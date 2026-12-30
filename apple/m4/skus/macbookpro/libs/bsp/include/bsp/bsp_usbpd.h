#ifndef BSP_USBPD_H
#define BSP_USBPD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_USBPD_PORTS 3

#define BSP_USBPD_STATUS_PLUG      (1u << 0)
#define BSP_USBPD_STATUS_FLIP      (1u << 4)
#define BSP_USBPD_STATUS_PORTROLE  (1u << 5)
#define BSP_USBPD_STATUS_DATAROLE  (1u << 6)
#define BSP_USBPD_STATUS_OVERCURRENT (1u << 16)
#define BSP_USBPD_STATUS_HIGH_VOLTAGE (1u << 28)
#define BSP_USBPD_STATUS_LOW_VOLTAGE  (1u << 29)
#define BSP_USBPD_STATUS_CC_STATE(x) (((x) >> 1) & 7u)
#define BSP_USBPD_STATUS_VBUS_STATE(x) (((x) >> 20) & 3u)
#define BSP_USBPD_STATUS_HOST_PRESENT(x) (((x) >> 22) & 3u)
#define BSP_USBPD_DATA_CONNECTION  (1u << 0)
#define BSP_USBPD_DATA_UPSIDE_DOWN (1u << 1)
#define BSP_USBPD_DATA_ACTIVE_CABLE (1u << 2)
#define BSP_USBPD_DATA_USB2        (1u << 4)
#define BSP_USBPD_DATA_USB3        (1u << 5)
#define BSP_USBPD_DATA_USB3_GEN2   (1u << 6)
#define BSP_USBPD_DATA_USB_DATA_ROLE (1u << 7)
#define BSP_USBPD_DATA_DP          (1u << 8)
#define BSP_USBPD_DATA_DP_SINK     (1u << 9)
#define BSP_USBPD_DATA_HPD_IRQ     (1u << 14)
#define BSP_USBPD_DATA_HPD_LEVEL   (1u << 15)
#define BSP_USBPD_DATA_TBT         (1u << 16)
#define BSP_USBPD_DATA_TBT_TYPE    (1u << 17)
#define BSP_USBPD_DATA_OPTICAL_CABLE (1u << 18)
#define BSP_USBPD_DATA_ACTIVE_LINK_TRAIN (1u << 20)
#define BSP_USBPD_DATA_USB4        (1u << 23)
#define BSP_USBPD_DATA_POWER_MISMATCH (1u << 24)
#define BSP_USBPD_DP_PIN_ASSIGN(x) \
    (((((x) >> 10) & 3u) << 1) | (((x) >> 5) & 1u))
#define BSP_USBPD_STATUS_OVERCURRENT_BIT(x) (((x) >> 16) & 1u)
#define BSP_USBPD_POWER_CONNECTION(x) ((x) & 1u)
#define BSP_USBPD_POWER_SOURCESINK(x) (((x) >> 1) & 1u)
#define BSP_USBPD_POWER_PWROPMODE(x) (((x) >> 2) & 3u)
#define BSP_USBPD_PD_PORT_TYPE(x) (((x) >> 4) & 3u)

typedef struct {
    uint8_t usid;
    const char* label;
    int ok;
    uint32_t vid;
    char mode[5];
    uint32_t status;
    uint32_t data_status;
    uint16_t power_status;
    uint8_t pd_status;
    uint8_t system_power_state;
    uint32_t rdo;
    uint32_t pdo;
    uint32_t fw_version;
    uint32_t partner_id_header;
    uint32_t partner_cert_stat;
    uint32_t partner_product;
    uint32_t partner_vdo[3];
    uint8_t dp_status;
    uint32_t dp_status_tx;
    uint32_t dp_status_rx;
    uint32_t dp_configure;
    uint32_t dp_mode_data;
    uint8_t tbt_mode_status;
    uint32_t tbt_attention_vdo;
    uint16_t tbt_enter_vdo;
    uint16_t tbt_device_mode;
    uint8_t usb4_mode_status;
    uint32_t usb4_eudo;
} bsp_usbpd_port_t;

int bsp_usbpd_init(void);
int bsp_usbpd_boot_s0(uint8_t usid);
int bsp_usbpd_orientation(int index, int* flip);
int bsp_usbpd_dp_info(int index, int* flip, int* dp_pin, int* dp_hpd, int* attached);
int bsp_usbpd_probe(int index, bsp_usbpd_port_t* out);
int bsp_usbpd_read_reg(uint8_t usid, uint8_t reg, uint8_t* buf, uint32_t len);
int bsp_usbpd_write_reg(uint8_t usid, uint8_t reg, const uint8_t* buf, uint32_t len);
int bsp_usbpd_exec_cmd(uint8_t usid, const char cmd[4],
        const uint8_t* in, uint32_t in_len,
        uint8_t* out, uint32_t out_len, uint32_t timeout_ms);
int bsp_usbpd_set_data_role(uint8_t usid, int host);
int bsp_usbpd_set_power_role(uint8_t usid, int source);
int bsp_usbpd_set_system_power_state(uint8_t usid, uint8_t state);
int bsp_usbpd_usbw(uint8_t usid, uint8_t mode);
int bsp_usbpd_wake(uint8_t usid);
const char* bsp_usbpd_port_label(int index);
int bsp_usbpd_magsafe_boot(void);
int bsp_usbpd_magsafe_probe(bsp_usbpd_port_t* out);

#ifdef __cplusplus
}
#endif

#endif
