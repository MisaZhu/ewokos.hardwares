/* Offline gfx1151 compute case, compiled with LLVM/clang 23:
 *   clang -x cl -cl-std=CL2.0 --target=amdgcn-amd-amdhsa -mcpu=gfx1151 \
 *         -nogpulib -O2 -c fill_u32.cl -o fill_u32.o
 * Source:
 *   __kernel void fill_u32(__global uint *out, uint n, uint seed) {
 *       uint i = (uint)__builtin_amdgcn_workgroup_id_x() * 64u +
 *                (uint)__builtin_amdgcn_workitem_id_x();
 *       if (i < n) out[i] = seed ^ (i * 2654435761u);
 *   }
 * ABI: ELF .text[0..0x70) = fill_u32 entry, wave32, 4 VGPR, 8 SGPR,
 * user_sgpr_count=2 (s[0:1] = kernarg ptr), workgroup_id_x in s2,
 * v0 = local workitem_id_x, kernarg = { u64 out_mc; u32 n; u32 seed; },
 * max flat workgroup 256, local size 64 assumed by the multiply. */
#ifndef FILL_U32_GFX1151_H
#define FILL_U32_GFX1151_H
static const uint32_t gfx1151_fill_u32_code[] = {
    0xf4040100u, 0xf8000008u, 0xd6460000u, 0x04010c02u, 0xbe82007eu, 0xbf89fc07u,
    0xbf870001u, 0x7d980004u, 0xbfa50012u, 0xf4040000u, 0xf8000000u, 0x7e020280u,
    0xd72c0003u, 0x020200ffu, 0x9e3779b1u, 0xbf8700a2u, 0xd73c0001u, 0x02020082u,
    0xbf89fc07u, 0xd7006a00u, 0x02020200u, 0xbf870211u, 0xd5207c01u, 0x01aa0401u,
    0x3a040605u, 0xdc6a0000u, 0x007c0200u, 0xbfb00000u
};
#define GFX1151_FILL_U32_PGM_RSRC1 0xe0af0000u
#define GFX1151_FILL_U32_PGM_RSRC2 0x00000084u
#define GFX1151_FILL_U32_PGM_RSRC3 0x00000010u
#endif
