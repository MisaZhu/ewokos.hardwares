/* SPDX-License-Identifier: MIT */
#ifndef DISPLAYD_PMGR_H
#define DISPLAYD_PMGR_H
#include "types.h"

int pmgr_init(void);
int pmgr_adt_power_enable(const char* path);
int pmgr_adt_power_disable(const char* path);
int pmgr_adt_power_is_active(const char* path);
int pmgr_reset(int die, const char* name);
int pmgr_power_on(int die, const char* name);
#endif
