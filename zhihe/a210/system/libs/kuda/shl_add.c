// SPDX-License-Identifier: Apache-2.0
#include "toqr.h"
#include <csinn_data_structure.h>

extern int shl_rvv_add_fp32(struct csinn_tensor *, struct csinn_tensor *,
                            struct csinn_tensor *, struct csinn_diso_params *);

int toqr_shl_add(const float *a, const float *b, float *c, int count)
{
    struct csinn_tensor lhs = {
        .data = (void *)a, .dim_count = 1, .dim = {count},
        .dtype = CSINN_DTYPE_FLOAT32, .layout = CSINN_LAYOUT_N
    };
    struct csinn_tensor rhs = lhs;
    struct csinn_tensor out = lhs;
    struct csinn_diso_params params = {0};
    rhs.data = (void *)b;
    out.data = c;
    return shl_rvv_add_fp32(&lhs, &rhs, &out, &params) == CSINN_TRUE;
}
