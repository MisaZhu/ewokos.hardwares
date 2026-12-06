/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_DMA_H
#define GAOKUN_AUDIO_DMA_H
#include "gk_audio.h"
#define GK_AUDIO_DMA_BYTES 65536U
#define GK_AUDIO_DMA_IOVA 0x10000000U
#define GK_AUDIO_DMA_SID 0x0c01U
#define GK_AUDIO_DMA_DSP_ADDR_HI (GK_AUDIO_DMA_SID & 0xfU)
int gaokun_audio_dma_acquire(gk_audio_checkpoint_fn checkpoint);
int gaokun_audio_dma_release(void);
void *gaokun_audio_dma_buffer(void);
uint32_t gaokun_audio_dma_addr(void);
uint32_t gaokun_audio_dma_addr_hi(void);
void gaokun_audio_dma_publish(void);
void gaokun_audio_dma_dump_fault(void);
#endif