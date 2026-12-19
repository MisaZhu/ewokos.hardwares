/* Offline gfx1151 compute case, compiled with LLVM/clang 23:
 *   clang -x cl -cl-std=CL2.0 --target=amdgcn-amd-amdhsa -mcpu=gfx1151 \
 *         -nogpulib -O2 -c add3.cl -o add3.o
 * Source:
 *   __kernel void add3(__global uint *a, __global uint *b,
 *                      __global uint *c, uint n) {
 *       uint i = (uint)__builtin_amdgcn_workgroup_id_x() * 64u +
 *                (uint)__builtin_amdgcn_workitem_id_x();
 *       if (i < n) c[i] = a[i] + b[i];
 *   }
 * ABI: ELF .text[0..0xa4) = add3 entry, wave32, 6 VGPR, 10 SGPR,
 * user_sgpr_count=2 (s[0:1] = kernarg ptr), workgroup_id_x in s2,
 * v0 = local workitem_id_x, kernarg = { u64 a; u64 b; u64 c; u32 n; },
 * kernarg_segment_size=28, local size 64 assumed by the multiply. */
#ifndef ADD3_GFX1151_H
#define ADD3_GFX1151_H
static const uint32_t gfx1151_add3_code[] = {
    0xf40000c0u, 0xf8000018u, 0xd6460000u, 0x04010c02u, 0xbe82007eu, 0xbf89fc07u,
    0xbf870001u, 0x7d980003u, 0xbfa5001fu, 0xf4080100u, 0xf8000000u, 0x7e020280u,
    0xf4040000u, 0xf8000010u, 0xbf8700a1u, 0xd73c0000u, 0x02020082u, 0xbf89fc07u,
    0xd7006a02u, 0x02020004u, 0xbf8700a1u, 0xd5207c03u, 0x01aa0205u, 0xd7006a04u,
    0x02020006u, 0xd5207c05u, 0x01aa0207u, 0xdc520000u, 0x027c0002u, 0xdc520000u,
    0x037c0004u, 0xd7006a00u, 0x02020000u, 0xbf870001u, 0xd5207c01u, 0x01aa0201u,
    0xbf8903f7u, 0x4a040503u, 0xdc6a0000u, 0x007c0200u, 0xbfb00000u
};
#define GFX1151_ADD3_PGM_RSRC1 0xe0af0000u
#define GFX1151_ADD3_PGM_RSRC2 0x00000084u
#define GFX1151_ADD3_PGM_RSRC3 0x00000020u
#endif
