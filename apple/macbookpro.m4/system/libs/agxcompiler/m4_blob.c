/* m4_blob.c - Apple9 launch-blob synthesis. See m4_blob.h for the decoded
 * layout and the reference-blob evidence behind every fixed byte. */
#include "m4_blob.h"
#include "agx_apple9_encoding.h"
#include "agx_apple9_profile.h"

#include <stdlib.h>
#include <string.h>

#define M4_LAUNCH_BODY_BYTES 28u
#define M4_LAUNCH_BRANCH_BYTES 10u
#define M4_LAUNCH_STOP_BYTES 4u

size_t
m4_blob_launch_size(unsigned n)
{
   return (size_t)(4 + 2 * n) * 8 + M4_LAUNCH_BODY_BYTES +
          (size_t)(2 * n + 2) * 4 + M4_LAUNCH_BRANCH_BYTES +
          M4_LAUNCH_STOP_BYTES;
}

size_t
m4_blob_launch_body_offset(unsigned n)
{
   return (size_t)(4 + 2 * n) * 8;
}

/* body+8: 77 01 [0x2a|((u&1)<<7)] [u>>1] 00 00 00 02, u = entry_offset>>6 */
static bool
entry_word(uint8_t out[8], uint32_t entry_offset)
{
   if ((entry_offset & 63) || entry_offset >= 0x8000)
      return false;
   uint32_t u = entry_offset >> 6;
   const uint8_t bytes[8] = {
      0x77, 0x01, (uint8_t)(0x2a | ((u & 1) << 7)), (uint8_t)(u >> 1),
      0x00, 0x00, 0x00, 0x02,
   };
   memcpy(out, bytes, sizeof(bytes));
   return true;
}

uint8_t *
m4_blob_launch(unsigned n, uint32_t entry_offset, uint16_t frame_size,
               size_t *out_size)
{
   if (n > AGX_APPLE9_COMPUTE_MAX_RESOURCES)
      return NULL;
   size_t sz = m4_blob_launch_size(n);
   uint8_t *b = (uint8_t *)calloc(1, sz);
   if (!b)
      return NULL;

   /* literal32 region: reg2=0, reg3=2, reg18/19 geom VA, reg20+ resource VAs.
    * All VAs are zero placeholders: agx_dispatch_kllm patches reg18/19 with
    * CJ_DATA_VA+geom_off and reg20+2i with the resource i VA per dispatch. */
   size_t off = 0;
   agx_apple9_encode_literal32(b + off, 2, 0); off += 8;
   agx_apple9_encode_literal32(b + off, 3, 2); off += 8;
   agx_apple9_encode_literal32(b + off, 18, 0); off += 8;
   agx_apple9_encode_literal32(b + off, 19, 0); off += 8;
   for (unsigned i = 0; i < n; ++i) {
      agx_apple9_encode_literal32(b + off, 20 + 2 * i, 0); off += 8;
      agx_apple9_encode_literal32(b + off, 21 + 2 * i, 0); off += 8;
   }

   /* fixed body */
   static const uint8_t body0[8] = {0x77, 0x00, 0x2a, 0x41, 0, 0, 0, 0};
   static const uint8_t body2[12] = {0x80, 0x00, 0xf7, 0x00, 0x2a, 0,
                                     0, 0, 0, 0, 0, 0};
   memcpy(b + off, body0, sizeof(body0));
   if (!entry_word(b + off + 8, entry_offset)) {
      free(b);
      return NULL;
   }
   memcpy(b + off + 16, body2, sizeof(body2));
   /* body bytes 23-24 = the launch's per-thread frame size, a 16-bit LE
    * byte count covering the atomic-return frame AND the register-spill
    * scratch frame. Device-verified with a controlled spilling probe:
    * frame 0 corrupts SAVE/FILL data (wrong results, cross-thread scratch
    * aliasing), the exact scratch byte count restores bit-exact results,
    * and 320B needs the second byte (0x140 -> 40 01) - a single-byte field
    * truncates it. A shader with atomics never retires when it is 0. */
   b[off + 16 + 7] = (uint8_t)(frame_size & 0xffu);
   b[off + 16 + 8] = (uint8_t)(frame_size >> 8);
   off += M4_LAUNCH_BODY_BYTES;

   /* argument words: move reg18+i into argument window slot i. The first
    * transfer reuses the table-load dependency slot (wait=false), matching
    * every reference launch. */
   for (unsigned i = 0; i < 2 * n + 2; ++i) {
      agx_apple9_encode_argument_word(b + off, i, 18 + i, false);
      off += 4;
   }

   /* trailing relative branch to the shader code entry (0f 00 54 + 48-bit
    * LE disp relative to the branch address), then STOP. The disp is a zero
    * placeholder: agx_shader_register patches it once the main/launch code
    * offsets are assigned, and agx_relocate_launch_branch adjusts it when
    * the blob moves to the dynamic launch window. Without this branch the
    * launch program STOPs and the shader never starts (device-verified). */
   static const uint8_t branch[10] = {0x0f, 0x00, 0x54, 0, 0, 0, 0, 0, 0, 0};
   memcpy(b + off, branch, sizeof(branch));
   off += M4_LAUNCH_BRANCH_BYTES;

   /* STOP */
   static const uint8_t stop[4] = {0x0e, 0x00, 0x00, 0x00};
   memcpy(b + off, stop, sizeof(stop));

   if (out_size)
      *out_size = sz;
   return b;
}

bool
m4_blob_patch_entry(uint8_t *launch, unsigned n, uint32_t entry_offset)
{
   return entry_word(launch + m4_blob_launch_body_offset(n) + 8, entry_offset);
}

uint8_t *
m4_blob_preamble(unsigned n, size_t *out_size)
{
   if (n == 0 || n > AGX_APPLE9_COMPUTE_MAX_RESOURCES)
      return NULL;

   /* Minimal reference compute preamble (kllm_silu_mul, rc=2), byte-exact.
    * The 16-byte prologue is shared by every reference compute preamble; its
    * byte 6 carries resource_count-1 (silu/attn/rmsnorm/rope rc=2 -> 01,
    * q4k_gu_s rc=3 -> 02, q4k_s4/q6k_t4a rc=4 -> 03): a device load of the
    * params pointer (argument window slot rc-1) into r0. The 4-byte epilogue
    * publishes r0 into the preamble uniform region, which starts right after
    * the launch argument window (2n+2 dwords) rounded up to a 4-dword
    * boundary: dst = align4(2n+2) (rc=2/3 -> 8, rc=4 -> 12, verified across
    * the whole reference corpus). A fixed dst=8 lands INSIDE the launch
    * window for rc=4 and clobbers resource 3's VA low word (device-verified:
    * every store then misses, changed=0). STOP closes the form. */
   static const uint8_t form[M4_BLOB_PREAMBLE_BYTES] = {
      0x0c, 0x00, 0x67, 0x00, 0x44, 0x00, 0x01, 0x80,
      0x20, 0x00, 0x51, 0x01, 0x00, 0x40, 0x42, 0x00,
      0x8b, 0x00, 0x09, 0xc4, 0x0e, 0x00, 0x00, 0x00,
   };
   uint8_t *b = (uint8_t *)malloc(sizeof(form));
   if (!b)
      return NULL;
   memcpy(b, form, sizeof(form));
   b[6] = (uint8_t)(n - 1);
   unsigned dst = (2 * n + 2 + 3) & ~3u;
   if (!agx_apple9_encode_argument_word(b + 16, dst, 0, false)) {
      free(b);
      return NULL;
   }
   /* the reference epilogue transfer carries byte3=0xc4 (bits 6+7), unlike
    * the launch window's plain 0x04 words; match it byte-exact */
   b[19] = 0xc4;
   if (out_size)
      *out_size = sizeof(form);
   return b;
}