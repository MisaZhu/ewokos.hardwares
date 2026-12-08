// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_H
#define A210_TOQR_H

#define TOQR_MODULE_IMAGE "TOQR/1\nvec_add(f32[],f32[],f32[],i32)\n"

#define TOQR_LLAMA_SHL "TOQR/1 llama-libllm-v1 vec_add=shl-rvv\n"
#define TOQR_LLAMA_SCALAR "TOQR/1 llama-libllm-v1 vec_add=scalar\n"

int toqr_rvv_available(void);
int toqr_shl_add(const float *a, const float *b, float *c, int count);
unsigned long toqr_shl_launches(void);

#endif
