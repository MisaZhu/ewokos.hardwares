/* m4_blob.h - Apple9 launch-blob synthesis for the kudacc m4 backend.
 *
 * A launch program is the literal32 region + fixed body + argument-word
 * sequence + trailing relative branch + STOP, decoded byte-exact from the
 * kllm reference blobs. The branch is the control transfer that starts the
 * shader: a branchless launch STOPs after the argument moves and the job
 * never retires (device-verified timeout). The branch targets the main's
 * code entry (main + code_entry): the per-threadgroup preamble. The tiny
 * mains are per-thread code at offset 0, so the packer appends the minimal
 * reference preamble (m4_blob_preamble) after the main and sets code_entry
 * to its offset; the entry word meanwhile targets the main at offset 0.
 *
 * Layout (N = resource count):
 *   literal32 x(4+2N): reg2=0, reg3=2, reg18/19 = geom VA (runtime patch),
 *                      reg20+2i / reg21+2i = resource i VA (runtime patch)
 *   body 28B:          77 00 2a 41 00 00 00 00
 *                      77 01 <entry word> 00 00 00 02
 *                      80 00 f7 00 2a 00 00 00
 *                      00 00 00 <frame size, 16-bit LE>
 *   argument_word x(2N+2): dst=i, src=18+i, wait=false (0x0b instruction,
 *                      moves reg18+ into the main's argument window)
 *   branch 10B:        0f 00 54 + 48-bit LE disp (relative to the branch
 *                      address; zero placeholder, runtime patches it)
 *   STOP 4B:           0e 00 00 00
 *
 * The entry word encodes entry_offset in 64-byte units (9 bits, verified
 * against all 8 reference shader programs): byte2 = 0x2a | ((u&1)<<7),
 * byte3 = u>>1, where u = entry_offset>>6. entry_offset is assigned by the
 * runtime at shader registration, so the packer bakes 0 and the runtime
 * patches it with m4_blob_patch_entry().
 */
#ifndef M4_BLOB_H
#define M4_BLOB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Total launch size for N resources: (4+2N)*8 + 28 + (2N+2)*4 + 10 + 4. */
size_t m4_blob_launch_size(unsigned resource_count);

/* Offset of the 28-byte body (== end of the literal region). */
size_t m4_blob_launch_body_offset(unsigned resource_count);

/* Synthesize a launch blob. entry_offset must be 64B-aligned and < 0x8000
 * (the 9-bit entry-word field); pass 0 when the runtime assigns it later.
 * frame_size is the per-thread frame byte count at body bytes 23-24
 * (16-bit LE): declare max(profile->atomic_frame_size, profile->scratch_size)
 * so both the atomic-return frame (4 when the shader uses atomics; a shader
 * with atomics never retires without it) and the register-spill scratch
 * frame are reserved. Device-verified: an undersized frame corrupts
 * SAVE/FILL spill data, and scratch > 255B needs the second byte.
 * resource_count <= 18. Returns a malloc-backed blob (caller frees) or NULL
 * on invalid arguments / OOM. All VA literals are zero placeholders patched
 * per dispatch by agx_dispatch_kllm. */
uint8_t *m4_blob_launch(unsigned resource_count, uint32_t entry_offset,
                        uint16_t frame_size, size_t *out_size);

/* Rewrite the entry word of a synthesized launch in place (runtime shader
 * registration). Returns false on invalid entry_offset. */
bool m4_blob_patch_entry(uint8_t *launch, unsigned resource_count,
                         uint32_t entry_offset);

/* Fixed preamble byte length (the minimal proven reference form below). */
#define M4_BLOB_PREAMBLE_BYTES 24u

/* Synthesize the per-threadgroup preamble that the launch's trailing branch
 * targets (the main's code entry). The tiny mains are per-thread code at
 * offset 0; without a preamble the branch points the firmware's preamble
 * phase at that per-thread code, which reads thread IDs that are invalid in
 * the preamble phase and never retires (device-verified timeout). This is
 * the minimal kllm_silu_mul preamble, byte-exact from the reference corpus:
 * a 16-byte prologue shared by every reference compute preamble (byte 6 =
 * resource_count-1, verified across rc=2/3/4) plus a 4-byte epilogue that
 * publishes r0 (the params pointer) at argument-window dword
 * align4(2*resource_count+2) — the first slot past the launch argument
 * window, rounded to a 4-dword boundary (rc=2/3 -> 8, rc=4 -> 12, verified
 * across the reference corpus; a fixed dst=8 clobbers resource 3's VA for
 * rc=4, device-verified) — and STOP. The Apple9 tiny subset (elementwise /
 * grid-stride, no shared memory / barriers / shuffle) needs no
 * kernel-specific uniforms and its mains consume no preamble registers, so
 * this minimal form suffices.
 * resource_count <= 8. Returns a malloc-backed blob (caller frees) or NULL. */
uint8_t *m4_blob_preamble(unsigned resource_count, size_t *out_size);

#ifdef __cplusplus
}
#endif

#endif /* M4_BLOB_H */