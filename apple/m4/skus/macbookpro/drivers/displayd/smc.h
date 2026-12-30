/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef SMC_H
#define SMC_H

#include "asc.h"
#include "rtkit.h"
#include "types.h"

typedef struct smc_dev smc_dev_t;
typedef void (*smc_notify_cb_t)(u64 event);

void smc_set_notify_cb(smc_notify_cb_t cb);

int smc_write_u32(smc_dev_t *smc, u32 key, u32 value);
int smc_write(smc_dev_t *smc, u32 key, const void *buf, u32 len);
int smc_write_u16(smc_dev_t *smc, u32 key, u16 value);
int smc_write_u8(smc_dev_t *smc, u32 key, u8 value);
int smc_write_flag(smc_dev_t *smc, u32 key, bool value);
int smc_read_u32(smc_dev_t *smc, u32 key, u32 *value);
int smc_read_u16(smc_dev_t *smc, u32 key, u16 *value);
int smc_read_u8(smc_dev_t *smc, u32 key, u8 *value);
int smc_read_flag(smc_dev_t *smc, u32 key, bool *value);
/* Read a key with payload <=255 bytes; >4 bytes come from SMC SRAM. */
int smc_read(smc_dev_t *smc, u32 key, void *buf, u32 size);

smc_dev_t *smc_init(void);
void smc_shutdown(smc_dev_t *smc);
/* Release host handles without quiescing the SMC. */
void smc_release(smc_dev_t *smc);

#endif
