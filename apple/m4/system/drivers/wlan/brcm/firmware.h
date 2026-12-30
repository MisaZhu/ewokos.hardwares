#ifndef __FIRMWARE_H__
#define __FIRMWARE_H__

#include <types.h>

uint8_t* brcmf_fw_get_firmware(uint32_t* len);
uint8_t* brcmf_fw_get_nvram(uint32_t* len);
uint8_t* brcmf_fw_get_nvram_fallback_only(uint32_t* len);
uint8_t* brcmf_fw_get_clm(uint32_t* len);
uint8_t* brcmf_fw_get_txcap(uint32_t* len);
bool brcmf_fw_get_macaddr(uint8_t mac[6]);

/* Board WiFi firmware variant, selected at runtime from the ADT root
 * compatible: "guam" on MacBook Pro (J604/J713), "sakhalin" on Mac mini
 * (J773g).  Used to build the brcmfmac4388c2-pcie.apple,<variant>.* paths. */
const char* brcmf_fw_variant(void);

#endif
