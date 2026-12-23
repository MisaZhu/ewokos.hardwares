// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <riscv_vector.h>
#include <stddef.h>
#include <stdint.h>

/* A full TORQ-Tile panel has exactly VLMAX(e8,m1) output columns.
 * Four consecutive packed vectors then occupy four whole registers.
 * Short panels must use their actual column pitch and skip this helper. */
static inline __attribute__((always_inline))
vint16m2_t torq_dot4(vint16m2_t x, vuint8m4_t w, const int8_t *a, size_t stride, size_t nr)
{
    x = __riscv_vwmaccsu_vx_i16m2(x, a[0], __riscv_vget_v_u8m4_u8m1(w, 0), nr);
    x = __riscv_vwmaccsu_vx_i16m2(x, a[stride], __riscv_vget_v_u8m4_u8m1(w, 1), nr);
    x = __riscv_vwmaccsu_vx_i16m2(x, a[2 * stride], __riscv_vget_v_u8m4_u8m1(w, 2), nr);
    return __riscv_vwmaccsu_vx_i16m2(x, a[3 * stride], __riscv_vget_v_u8m4_u8m1(w, 3), nr);
}
