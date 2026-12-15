/*
 * test_ldl.c - LDL/STL spill-slot encodings against nvcc sm_87 output.
 *
 * Reference words taken from a -maxrregcount=24 build that actually spills
 * (742 LDL / 372 STL).  Only the pre-control bits are compared: scheduling
 * control is the backend's own choice.
 */
#include <stdio.h>
#include <stdint.h>
#include "nv_sass.h"

static int fails;

static void chk(const char *what, const uint32_t w[4],
                uint32_t e0, uint32_t e1, uint32_t e2)
{
    if (w[0] != e0 || w[1] != e1 || w[2] != e2) {
        printf("  FAIL %s: %08x %08x %08x (want %08x %08x %08x)\n",
               what, w[0], w[1], w[2], e0, e1, e2);
        fails++;
    }
}

int main(void)
{
    uint32_t w[4];

    /* STL [R1+0x580], R5 */
    nv_stl(w, nv_gpr(1), nv_gpr(5), 0x580, NV_MT_B32, nv_ctrl_none());
    chk("STL [R1+0x580],R5", w, 0x01007387u, 0x00058005u, 0x00100800u);

    /* STL [R1+0x584], R6 */
    nv_stl(w, nv_gpr(1), nv_gpr(6), 0x584, NV_MT_B32, nv_ctrl_none());
    chk("STL [R1+0x584],R6", w, 0x01007387u, 0x00058406u, 0x00100800u);

    /* LDL R7, [R1+0xc] */
    nv_ldl(w, 7, nv_gpr(1), 0xc, NV_MT_B32, nv_ctrl_none());
    chk("LDL R7,[R1+0xc]", w, 0x01077983u, 0x00000c00u, 0x00300800u);

    /* LDL R5, [R1+0x14] */
    nv_ldl(w, 5, nv_gpr(1), 0x14, NV_MT_B32, nv_ctrl_none());
    chk("LDL R5,[R1+0x14]", w, 0x01057983u, 0x00001400u, 0x00300800u);

    printf("%d LDL/STL words checked, %d failures\n", 4, fails);
    return fails ? 1 : 0;
}
