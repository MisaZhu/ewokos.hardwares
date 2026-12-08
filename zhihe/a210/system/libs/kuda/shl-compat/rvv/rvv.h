#include <csinn_data_structure.h>
#include <riscv_vector.h>
int csinn_tensor_size(struct csinn_tensor *);
/* This image registers only the equal-shape vec_add signature. */
static inline int shl_rvv_binary_op_broadcast_fp32(struct csinn_tensor *a,
    struct csinn_tensor *b, struct csinn_tensor *c, void *cb[])
{
    (void)a; (void)b; (void)c; (void)cb;
    return CSINN_UNSUPPORT_LAYOUT;
}
