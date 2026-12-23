/* gfx1151 compute rect-copy shader (clang -x cl -std=CL2.0 -mcpu=gfx1151 -O2):
 * __kernel void copy_rect(__global uint *src, __global uint *dst,
 *     uint sx, uint sy, uint dx, uint dy, uint w, uint h,
 *     uint spitch, uint dpitch) {
 *   uint x = workgroup_id_x * 64 + workitem_id_x;
 *   uint y = workgroup_id_y;
 *   if (x < w && y < h)
 *     dst[(dy + y) * dpitch + dx + x] = src[(sy + y) * spitch + sx + x];
 * }
 * kernarg = { u64 src; u64 dst; u32 sx, sy, dx, dy, w, h, spitch, dpitch; }
 */
#ifndef SHADER_COPY_RECT_H
#define SHADER_COPY_RECT_H
static const uint32_t _copy_rect_code[] = {
    0xf40c0100u, 0xf8000010u, 0xd6460000u, 0x04010c02u, 0xbf89fc07u, 0xbf8704b1u, 0x7c980008u, 0xbf0a0903u,
    0x980280c1u, 0x8b02026au, 0xbf870009u, 0xbe882002u, 0xbfa50021u, 0xf4080300u, 0xf8000000u, 0x81000305u,
    0x7e040280u, 0x9600000au, 0xbf8704a9u, 0xd6550001u, 0x04000800u, 0x81000307u, 0x9600000bu, 0xbf8700a1u,
    0xd73c0003u, 0x02020282u, 0xd6550001u, 0x04000c00u, 0xd73c0000u, 0x02020282u, 0xbf89fc07u, 0xbf870093u,
    0xd7006a03u, 0x0202060cu, 0xd5207c04u, 0x01aa080du, 0xbf870093u, 0xd7006a00u, 0x0202000eu, 0xd5207c01u,
    0x01aa020fu, 0xdc520000u, 0x037c0003u, 0xbf8903f7u, 0xdc6a0000u, 0x007c0300u, 0xbfb00000u,
};
#define COPY_RECT_RSRC1 0xe0af0000u
#define COPY_RECT_RSRC2 0x00000184u
#define COPY_RECT_RSRC3 0x00000020u
static const uint32_t _copy_rect_vec_code[49u] = {
    0xf40c0100u, 0xf8000010u, 0x30000082u, 0xbf8700a1u, 0xd6460000u, 0x04011002u, 0xbf89fc07u, 0x7c980008u,
    0xbf0a0903u, 0x980280c1u, 0xbf870499u, 0x8b02026au, 0xbe882002u, 0xbfa50022u, 0xf4080300u, 0xf8000000u,
    0x81000305u, 0x7e0a0280u, 0x9600000au, 0xbf870129u, 0xd6550004u, 0x04000800u, 0x81000307u, 0x7e0e0305u,
    0x9600000bu, 0xbf8700a2u, 0xd73c0001u, 0x02020882u, 0xd6550006u, 0x04000c00u, 0xd73c0005u, 0x02020c82u,
    0xbf89fc07u, 0xbf870093u, 0xd7006a01u, 0x0202020cu, 0xd5207c02u, 0x01aa040du, 0xbf870093u, 0xd7006a05u,
    0x02020a0eu, 0xd5207c06u, 0x01aa0c0fu, 0xdc5e0000u, 0x017c0001u, 0xbf8903f7u, 0xdc760000u, 0x007c0105u,
    0xbfb00000u,
};
#define COPY_RECT_VEC_RSRC1 0xe0af0000u
#define COPY_RECT_VEC_RSRC2 0x00000184u
#define COPY_RECT_VEC_RSRC3 0x00000020u
#endif
