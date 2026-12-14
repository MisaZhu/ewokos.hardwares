#ifndef K3_AIA_H
#define K3_AIA_H

#include <stdint.h>

#define K3_AIA_UART0_IRQ 42
#define K3_AIA_MAX_SOURCE 512

int32_t k3_aia_init(void);
void k3_aia_core_init(uint32_t hart);
int32_t k3_aia_enable(uint32_t source, uint32_t hart);
int32_t k3_aia_configure_source(uint32_t source, uint32_t hart);
void k3_aia_disable(uint32_t source);
uint32_t k3_aia_claim(void);
void k3_aia_enable_domain(void);
void k3_aia_setup_msi_addr(void);

#endif
