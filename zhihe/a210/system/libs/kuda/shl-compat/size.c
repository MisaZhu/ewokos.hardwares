// SPDX-License-Identifier: Apache-2.0
#include <csinn_data_structure.h>

/* The only SHL invocation in this translation unit is the bridge's equally
 * sized, one-dimensional contiguous FP32 add. */
static int toqr_tensor_size(struct csinn_tensor *tensor)
{
    return tensor->dim_count == 1 ? tensor->dim[0] : 0;
}
#define csinn_tensor_size toqr_tensor_size
