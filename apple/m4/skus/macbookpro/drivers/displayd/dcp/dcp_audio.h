/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DCP_AUDIO_H
#define DCP_AUDIO_H
#include "../dcp.h"

int dcp_audio_probe(dcp_dev_t* dcp);
void dcp_audio_shutdown(dcp_dev_t* dcp);
void dcp_audio_reset_cookie(void);

#endif
