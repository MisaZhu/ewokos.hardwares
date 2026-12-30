#ifndef __M4_WIFI_H__
#define __M4_WIFI_H__

#include <stdint.h>
#include <stdbool.h>

#define M4_WIFI_MAX_APS 64

struct m4_ap_info {
    char ssid[33];
    uint8_t bssid[6];
    uint8_t channel;
    int16_t rssi;
    char type[12];
    char auth[24];
    char cipher[16];
};

int m4_wifi_init(void);
void m4_wifi_poll(void);

int m4_wifi_scan_start(void);
int m4_wifi_scan_done(void);
void m4_wifi_scan_clear(void);
int m4_wifi_ap_count(void);
const struct m4_ap_info* m4_wifi_ap_get(int idx);

int m4_wifi_connect(const char* ssid, const char* pmk_hex);
int m4_wifi_link_state(void); /* 0 idle,1 scanning,2 connecting,3 connected */
void m4_wifi_disconnect(void);
void m4_wifi_abort_scan(void);

int m4_wifi_rx_pending(void);
int m4_wifi_rx_pop(uint8_t* buf, int size);
int m4_wifi_tx_enqueue(const uint8_t* frame, int len);
int m4_wifi_tx_pending(void);
bool m4_wifi_tx_writable(void);

void m4_wifi_get_mac(uint8_t mac[6]);
bool m4_wifi_mac_ready(void);

int m4_wifi_last_event(uint32_t* event, uint32_t* status, uint32_t* reason);
int m4_wifi_last_error(void);
const char* m4_wifi_state_reason(void);

/* hook implemented by brcm/command.c */
int m4_wlan_dcmd(int ifidx, uint32_t cmd, void* buf, uint32_t len,
        int set, int32_t* fwerr, uint32_t* ret_len);

#endif
