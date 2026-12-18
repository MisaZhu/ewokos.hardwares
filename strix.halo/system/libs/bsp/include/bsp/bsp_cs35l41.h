#ifndef BSP_CS35L41_H
#define BSP_CS35L41_H

#ifdef __cplusplus
extern "C" {
#endif

/* Probe and initialize the dual CS35L41 speaker amplifiers. 0 on success. */
int bsp_cs35l41_init(void);
int bsp_cs35l41_ready(void);
int bsp_cs35l41_set_mute(int mute);

#ifdef __cplusplus
}
#endif

#endif
