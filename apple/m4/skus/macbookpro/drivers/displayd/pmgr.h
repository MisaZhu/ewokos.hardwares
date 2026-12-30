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
/* PS_PROT DART clock-protection slices (T8132 @ 0x38079c000). */
int pmgr_ps_prot_clear(u32 slice, u32* saved);
int pmgr_ps_prot_restore(u32 slice, u32 saved);
/* T8132 PMC display BWR/boost interface enables (@ 0x3828aa000). */
int pmgr_pmc_interface_set(u32 bwr_bit, u32 boost_bit, int on);
int pmgr_pmc_disp0_init(void);
int pmgr_pmc_disp0_off(u32* saved_bits);
void pmgr_pmc_disp0_on(u32 saved_bits);
#endif
