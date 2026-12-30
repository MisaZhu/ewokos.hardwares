#ifndef BSP_AOP_H
#define BSP_AOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Patch AOP bootargs, map firmware segments and run the RTKit HELLO handshake.
 * Returns 0 on success; a negative or positive stage code on failure. */
int bsp_aop_probe(void);
int bsp_aop_play_tone(int use_spkr, uint32_t hold_ms);
int bsp_aop_set_cout_rate(uint32_t rate);
int bsp_aop_capture_probe(uint32_t hold_ms);
int bsp_aop_capture_stream_open(void);
int bsp_aop_capture_stream_pop(uint8_t** period_ptr);
void bsp_aop_capture_stream_close(void);
uint32_t bsp_aop_capture_stream_period_bytes(void);
int bsp_aop_hpai_capture_stream_open(void);
int bsp_aop_hpai_capture_stream_pop(uint8_t** period_ptr);
void bsp_aop_hpai_capture_stream_close(void);
uint32_t bsp_aop_hpai_capture_stream_period_bytes(void);
int bsp_aop_last_stage(void);

/* Streaming PCM output (48 kHz, 32-bit slots; stereo for cout, 6 slots for spkr). */
int bsp_aop_audio_stream_open(int use_spkr);
int bsp_aop_audio_stream_open_rate(int use_spkr, uint32_t rate);
uint32_t bsp_aop_audio_stream_period_bytes(void);
uint32_t bsp_aop_audio_stream_frame_bytes(void);
uint32_t bsp_aop_audio_stream_channels(void);
int bsp_aop_audio_stream_pop_free(uint8_t** period_ptr);
int bsp_aop_audio_stream_service(void);
void bsp_aop_audio_stream_close(void);

#ifdef __cplusplus
}
#endif

#endif
