/* Host test: structured control flow through nv_be_compile_compute.
 * Three kernels exercise the branch/phi/return/loop machinery:
 *   if_else_phi  - if/else producing a value (phi resolved by SEL)
 *   early_return - the shadertoy-wrapper bounds check (divergent return)
 *   loop_break   - a loop with a break (back edge + BSSY/BSYNC), no SSA phi
 * Each is compiled, wrapped into a cubin, parsed back, and written for the
 * nvdisasm round-trip. */
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "nv_backend.h"
#include "nv_sass.h"
#include "nv_cubin.h"
#include "cubin.h"
#include "nv_emu.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); exit(1); \
} } while (0)

static nir_shader* new_shader(void) {
    nir_shader* s = nir_shader_create(NULL, MESA_SHADER_COMPUTE,
                                      nv_be_nir_options());
    s->info.workgroup_size[0] = 8;
    s->info.workgroup_size[1] = 8;
    s->info.workgroup_size[2] = 1;
    return s;
}

static void check_resume_targets(const struct nv_be_result* be, int need_sync) {
    unsigned bssy = 0, bsync = 0;
    unsigned n = be->bin_words / 4;
    for (unsigned i = 0; i < n; i++) {
        const uint32_t* w = be->bin + i * 4;
        if ((w[0] & 0xfff) == 0x941) bsync++;
        if ((w[0] & 0xfff) != 0x945) continue;
        bssy++;
        int64_t rel = (int64_t)((w[1] >> 2) ^ 0x20000000u) - 0x20000000;
        CK(rel % 4 == 0);
        int64_t target = (int64_t)i + 1 + rel / 4;
        CK(target > 0 && target < n);
        /* The arrival instruction is before the resume PC, not at it. */
        const uint32_t* arrival = be->bin + (target - 1) * 4;
        CK((arrival[0] & 0xfff) == 0x941);
        CK(((arrival[0] >> 16) & 0xf) == ((w[0] >> 16) & 0xf));
    }
    CK(bssy == bsync);
    CK(!need_sync || bssy > 0);
}

static void check_cubin(struct nv_be_result* be, const char* name, int need_sync) {
    check_resume_targets(be, need_sync);
    uint32_t need = nv_cubin_build(be->bin, be->bin_words, &be->meta, name,
                                   NULL, 0, NULL, 0, NULL, 0);
    CK(need > 0);
    uint8_t* buf = malloc(need);
    CK(nv_cubin_build(be->bin, be->bin_words, &be->meta, name,
                      NULL, 0, NULL, 0, buf, need) == need);
    struct cubin_image img;
    CK(cubin_parse(&img, buf, need) == KUBIN_OK);
    const struct cubin_kernel* k = cubin_find_kernel(&img, name);
    CK(k && k->text_size == be->bin_words * 4 && k->nexit >= 1);
    char path[128];
    snprintf(path, sizeof(path), "synth_cf_%s.cubin", name);
    FILE* f = fopen(path, "wb");
    fwrite(buf, 1, need, f); fclose(f);
    printf("  %s: %u instrs, %u GPRs, %u exits -> %s\n",
           name, be->bin_words / 4, k->reg_count, k->nexit, path);
    free(buf);
}

static void compile(nir_shader* s, const char* name, int need_sync) {
    struct nv_be_result be;
    char log[1024] = {0};
    if (!nv_be_compile_compute(s, &be, 1, log, sizeof(log))) {
        fprintf(stderr, "COMPILE FAIL %s: %s\n", name, log);
        exit(1);
    }
    check_cubin(&be, name, need_sync);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static nir_def* load_counter(nir_builder* b, nir_def* off) {
    nir_intrinsic_instr* ld =
        nir_intrinsic_instr_create(b->shader, nir_intrinsic_load_ssbo);
    ld->num_components = 1;
    nir_def_init(&ld->instr, &ld->def, 1, 32);
    ld->src[0] = nir_src_for_ssa(nir_imm_int(b, 0));
    ld->src[1] = nir_src_for_ssa(off);
    nir_intrinsic_set_access(ld, ACCESS_VOLATILE);
    nir_builder_instr_insert(b, &ld->instr);
    return &ld->def;
}

static void store_counter(nir_builder* b, nir_def* off, nir_def* val) {
    nir_intrinsic_instr* st =
        nir_intrinsic_instr_create(b->shader, nir_intrinsic_store_ssbo);
    st->num_components = 1;
    st->src[0] = nir_src_for_ssa(val);
    st->src[1] = nir_src_for_ssa(nir_imm_int(b, 0));
    st->src[2] = nir_src_for_ssa(off);
    nir_intrinsic_set_write_mask(st, 1);
    nir_intrinsic_set_access(st, ACCESS_VOLATILE);
    nir_builder_instr_insert(b, &st->instr);
}

static void test_shared_load_pipeline(unsigned mode) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = 32;
    s->info.workgroup_size[1] = 1;
    s->info.shared_size = 512;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* base = nir_imul_imm(&b, tid, 16);
    nir_def* input = load_counter(&b, base);
    for (unsigned j = 0; j < 4; j++)
        nir_store_shared(&b, nir_iadd_imm(&b, input, j), nir_iadd_imm(&b, base, 4 * j),
                         .align_mul = 4, .write_mask = 1);
    nir_intrinsic_instr* barrier = nir_intrinsic_instr_create(s, nir_intrinsic_barrier);
    nir_intrinsic_set_execution_scope(barrier, SCOPE_WORKGROUP);
    nir_intrinsic_set_memory_scope(barrier, SCOPE_WORKGROUP);
    nir_intrinsic_set_memory_semantics(barrier, NIR_MEMORY_ACQ_REL);
    nir_intrinsic_set_memory_modes(barrier, nir_var_mem_shared);
    nir_builder_instr_insert(&b, &barrier->instr);
    nir_def* v[4];
    nir_def* sum = nir_imm_float(&b, 0.0f);
    for (unsigned j = 0; j < 4; j++) {
        v[j] = nir_load_shared(&b, 1, 32, nir_iadd_imm(&b, base, 4 * j),
                               .align_mul = 4, .access = mode == 2 ? ACCESS_VOLATILE : 0);
        if (mode == 1)
            sum = nir_fadd(&b, sum, nir_fmul_imm(&b, v[j], (float)(j + 1)));
        if (mode == 3 && j == 0)
            nir_store_shared(&b, input, nir_iadd_imm(&b, base, 4),
                             .align_mul = 4, .write_mask = 1);
    }
    if (mode != 1)
        for (unsigned j = 0; j < 4; j++)
            sum = nir_fadd(&b, sum, nir_fmul_imm(&b, v[j], (float)(j + 1)));
    store_counter(&b, base, sum);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned wide = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        const uint32_t* w = be.bin + i;
        if ((w[0] & 511) == 0x184 && nv_get_field(w, 73, 76) == 6)
            wide++;
    }
    printf("  shared-load pipeline mode %u: %u LDS.128\n", mode, wide);
    CK(mode ? wide == 0 : wide == 1);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_incoming_phi(unsigned threads) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = threads;
    s->info.workgroup_size[1] = 1;
    nir_function* fn = nir_function_create(s, "main");
    nir_function_impl* impl = nir_function_impl_create(fn);
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 12);
    nir_def* x = load_counter(&b, off);
    nir_def* y = load_counter(&b, nir_iadd_imm(&b, off, 4));
    nir_if* cond = nir_push_if(&b, nir_ieq_imm(&b, nir_iand_imm(&b, tid, 1), 0));
    nir_push_else(&b, cond);
    nir_def* z = load_counter(&b, nir_iadd_imm(&b, off, 8));
    nir_def* xy = nir_ior(&b, nir_ushr_imm(&b, x, 16), nir_ishl_imm(&b, y, 16));
    nir_def* yz = nir_ior(&b, nir_ushr_imm(&b, y, 16), nir_ishl_imm(&b, z, 16));
    nir_pop_if(&b, cond);
    nir_def* first = nir_if_phi(&b, x, xy);
    nir_def* second = nir_if_phi(&b, y, yz);
    store_counter(&b, off, first);
    store_counter(&b, nir_iadd_imm(&b, off, 4), second);

    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    uint32_t data[256][3];
    for (unsigned i = 0; i < 256; ++i) {
        data[i][0] = 0x31325566u + i;
        data[i][1] = 0x77668899u + i;
        data[i][2] = 0xaabbccddu + i;
    }
    uint8_t cb0[NV_CB0_SIZE] = {0};
    uint64_t va = 0x10000;
    memcpy(cb0 + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {0};
    env.code = be.bin;
    env.ninstr = be.bin_words / 4;
    env.num_gprs = be.meta.num_gprs;
    env.cb0 = cb0;
    env.cb0_size = sizeof(cb0);
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    env.nmem = 1;
    env.block[0] = threads;
    env.block[1] = env.block[2] = 1;
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    const uint32_t cta[3] = {0};
    CK(e && nv_emu_run_cta(e, cta, err, sizeof(err)) == 0);
    for (unsigned i = 0; i < 256; ++i) {
        uint32_t x0 = 0x31325566u + i, y0 = 0x77668899u + i, z0 = 0xaabbccddu + i;
        bool shift = i < threads && (i & 1);
        CK(data[i][0] == (shift ? ((x0 >> 16) | (y0 << 16)) : x0));
        CK(data[i][1] == (shift ? ((y0 >> 16) | (z0 << 16)) : y0));
        CK(data[i][2] == z0);
    }
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_loop_resume(unsigned threads) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = threads;
    s->info.workgroup_size[1] = 1;
    nir_function* fn = nir_function_create(s, "main");
    nir_function_impl* impl = nir_function_impl_create(fn);
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* inner_off = nir_iadd_imm(&b, off, 4);
    nir_def* sum_off = nir_iadd_imm(&b, off, 8);
    nir_def* done_off = nir_iadd_imm(&b, off, 12);
    nir_def* limit = nir_iadd_imm(&b, nir_iand_imm(&b, tid, 3), 1);
    nir_if* guard = nir_push_if(&b, nir_ieq_imm(&b, tid, 0));
    nir_jump(&b, nir_jump_halt);
    nir_pop_if(&b, guard);

    /* Per-lane loop bounds, nested breaks, and continues through both scopes. */
    nir_loop* outer = nir_push_loop(&b);
    nir_def* count = load_counter(&b, off);
    nir_if* stop = nir_push_if(&b, nir_uge(&b, count, limit));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, stop);
    nir_def* next = nir_iadd_imm(&b, count, 1);
    store_counter(&b, off, next);
    nir_if* skip = nir_push_if(&b, nir_ieq_imm(&b, next, 1));
    nir_jump(&b, nir_jump_continue);
    nir_pop_if(&b, skip);
    store_counter(&b, inner_off, nir_imm_int(&b, 0));
    nir_loop* inner = nir_push_loop(&b);
    nir_def* j = load_counter(&b, inner_off);
    stop = nir_push_if(&b, nir_uge(&b, j, next));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, stop);
    nir_def* jnext = nir_iadd_imm(&b, j, 1);
    store_counter(&b, inner_off, jnext);
    skip = nir_push_if(&b, nir_ine_imm(&b, nir_iand_imm(&b, jnext, 1), 0));
    nir_jump(&b, nir_jump_continue);
    nir_pop_if(&b, skip);
    store_counter(&b, sum_off, nir_iadd_imm(&b, load_counter(&b, sum_off), 1));
    nir_pop_loop(&b, inner);
    nir_pop_loop(&b, outer);
    store_counter(&b, done_off, nir_imm_int(&b, 0x600d));

    struct nv_be_result be;
    char err[1024] = {0};
    if (!nv_be_compile_compute(s, &be, 1, err, sizeof(err))) {
        fprintf(stderr, "COMPILE FAIL nested loops: %s\n", err);
        exit(1);
    }
    /* A 1-thread workgroup folds tid.x to 0 (nir_lower_compute_system_values),
     * so dead-CF removes the halt-guarded loops and no scope survives. */
    check_resume_targets(&be, threads > 1);
    uint32_t data[256][4] = {{0}};
    uint8_t cb0[NV_CB0_SIZE] = {0};
    uint64_t va = 0x10000;
    memcpy(cb0 + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {0};
    env.code = be.bin;
    env.ninstr = be.bin_words / 4;
    env.num_gprs = be.meta.num_gprs;
    env.cb0 = cb0;
    env.cb0_size = sizeof(cb0);
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    env.nmem = 1;
    env.block[0] = threads;
    env.block[1] = env.block[2] = 1;
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    const uint32_t cta[3] = {0};
    if (!e || nv_emu_run_cta(e, cta, err, sizeof(err)) != 0) {
        fprintf(stderr, "EMU FAIL nested loops (%u threads): %s\n", threads, err);
        exit(1);
    }
    for (unsigned i = 0; i < 256; i++) {
        unsigned bound = i && i < threads ? (i & 3) + 1 : 0;
        unsigned sum = 0;
        for (unsigned k = 2; k <= bound; k++) sum += k / 2;
        CK(data[i][0] == bound);
        CK(data[i][1] == (bound > 1 ? bound : 0));
        CK(data[i][2] == sum);
        CK(data[i][3] == (bound ? 0x600d : 0));
    }
    printf("  nested break/continue/exit: %u threads, %u instrs, all lanes verified\n",
           threads, env.ninstr);
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_pure_alu_loop(unsigned threads) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = threads;
    s->info.workgroup_size[1] = 1;
    nir_function* fn = nir_function_create(s, "main");
    nir_function_impl* impl = nir_function_impl_create(fn);
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* initial = nir_iand_imm(&b, tid, 15);
    nir_def* initial_count = nir_imm_int(&b, 0);

    nir_loop* loop = nir_push_loop(&b);
    nir_phi_instr* value = nir_phi_instr_create(s);
    nir_def_init(&value->instr, &value->def, 1, 32);
    nir_builder_instr_insert(&b, &value->instr);
    nir_phi_instr* count = nir_phi_instr_create(s);
    nir_def_init(&count->instr, &count->def, 1, 32);
    nir_builder_instr_insert(&b, &count->instr);
    nir_if* stop = nir_push_if(&b, nir_ieq_imm(&b, &value->def, 0));
    nir_jump(&b, nir_jump_break);
    nir_push_else(&b, stop);
    nir_pop_if(&b, stop);
    nir_def* next_value = nir_ushr_imm(&b, &value->def, 1);
    nir_def* next_count = nir_iadd_imm(&b, &count->def, 3);
    nir_pop_loop(&b, loop);
    nir_phi_instr_add_src(value, nir_loop_predecessor_block(loop), initial);
    nir_phi_instr_add_src(value, nir_loop_last_block(loop), next_value);
    nir_phi_instr_add_src(count, nir_loop_predecessor_block(loop), initial_count);
    nir_phi_instr_add_src(count, nir_loop_last_block(loop), next_count);
    store_counter(&b, off, &count->def);
    store_counter(&b, nir_iadd_imm(&b, off, 4), &value->def);

    struct nv_be_result be;
    char err[1024] = {0};
    if (!nv_be_compile_compute(s, &be, 1, err, sizeof(err))) {
        fprintf(stderr, "COMPILE FAIL pure ALU loop: %s\n", err);
        exit(1);
    }
    check_resume_targets(&be, threads > 1);
    uint32_t data[256][2] = {{0}};
    uint8_t cb0[NV_CB0_SIZE] = {0};
    uint64_t va = 0x10000;
    memcpy(cb0 + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {0};
    env.code = be.bin;
    env.ninstr = be.bin_words / 4;
    env.num_gprs = be.meta.num_gprs;
    env.cb0 = cb0;
    env.cb0_size = sizeof(cb0);
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    env.nmem = 1;
    env.block[0] = threads;
    env.block[1] = env.block[2] = 1;
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    const uint32_t cta[3] = {0};
    if (!e || nv_emu_run_cta(e, cta, err, sizeof(err)) != 0) {
        fprintf(stderr, "EMU FAIL pure ALU loop (%u threads): %s\n", threads, err);
        exit(1);
    }
    for (unsigned i = 0; i < 256; i++) {
        unsigned v = i < threads ? i & 15 : 0;
        unsigned expected = 0;
        while (v) {
            v >>= 1;
            expected += 3;
        }
        CK(data[i][0] == expected);
        CK(data[i][1] == 0);
    }
    printf("  pure ALU loop phi/zero/varying trips: %u threads, %u instrs, all lanes verified\n",
           threads, env.ninstr);
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_ssbo_dispatch(unsigned width, unsigned fallback, bool vol, bool binary) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* key = nir_iand_imm(&b, tid, 3);
    nir_def* bit = nir_ine_imm(&b, nir_iand_imm(&b, key, 1), 0);
    nir_if* branch[2];
    nir_def* val[3][4];
    for (unsigned i = 0; i < 3; i++) {
        if (i < 2) {
            nir_def* cond = binary ? nir_bcsel(&b, bit, nir_imm_bool(&b, i != 0), nir_imm_bool(&b, i == 0))
                                   : nir_ieq_imm(&b, key, i);
            branch[i] = nir_push_if(&b, cond);
        }
        nir_def* id = nir_imm_int(&b, i < 2 ? i + 1 : fallback);
        nir_def* addr = binary && i == 1 ? nir_imul_imm(&b, key, 16) : off;
        for (unsigned j = 0; j < width; j++)
            val[i][j] = nir_load_ssbo(&b, 1, 32, id, nir_iadd_imm(&b, addr, 4 * j),
                .align_mul = 4, .access = ACCESS_NON_WRITEABLE | (vol ? ACCESS_VOLATILE : ACCESS_CAN_REORDER));
        if (i < 2) nir_push_else(&b, branch[i]);
    }
    for (int i = 1; i >= 0; i--) {
        nir_pop_if(&b, branch[i]);
        for (unsigned j = 0; j < width; j++)
            val[i][j] = nir_if_phi(&b, val[i][j], val[i+1][j]);
    }
    for (unsigned j = 0; j < width; j++)
        store_counter(&b, nir_iadd_imm(&b, off, 4 * j), val[0][j]);

    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned loads = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4)
        loads += (be.bin[i] & 0x1ff) == 0x181;
    bool fused = (binary || fallback == 1) && !vol;
    printf("  dispatch width=%u fallback=%u volatile=%u binary=%u: %u LDG\n", width, fallback, vol, binary, loads);
    CK(loads == (fused ? 1 : 3));
    uint32_t data[4][8][4] = {0};
    uint8_t cb[NV_CB0_SIZE] = {0};
    struct nv_emu_env env = {.code = be.bin, .ninstr = be.bin_words / 4,
        .num_gprs = be.meta.num_gprs, .cb0 = cb, .cb0_size = sizeof(cb), .nmem = 4, .block = {8,1,1}};
    for (unsigned k = 0; k < 4; k++) {
        uint64_t va = (k + 1) * 0x10000u;
        if (k && fused)
            va = ((uint64_t)(2 * k + 1) << 32) | 0xfffffff0u;
        memcpy(cb + NV_SSBO_BASE_OFF + 8 * k, &va, sizeof(va));
        env.mem[k] = (struct nv_emu_mem){va, (uint8_t*)data[k], sizeof(data[k])};
        for (unsigned t = 0; k && t < 8; t++)
            for (unsigned j = 0; j < width; j++) data[k][t][j] = 100 * k + 4 * t + j;
    }
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    if (!e || nv_emu_run_cta(e, (uint32_t[3]){0}, err, sizeof(err))) {
        fprintf(stderr, "dispatch: %s\n", err);
        exit(1);
    }
    for (unsigned t = 0; t < 8; t++) {
        unsigned key_value = t & (binary ? 1 : 3);
        unsigned binding = key_value < 2 ? key_value + 1 : fallback;
        unsigned row = binary && key_value ? (t & 3) : t;
        for (unsigned j = 0; j < width; j++)
            CK(data[0][t][j] == 100 * binding + 4 * row + j);
    }
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_reduction_shuffles(unsigned width) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = 32;
    s->info.workgroup_size[1] = 1;
    nir_function* fn = nir_function_create(s, "main");
    nir_function_impl* impl = nir_function_impl_create(fn);
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* initial[5] = {nir_imm_int(&b, 16)};
    for (unsigned i = 1; i <= width; i++)
        initial[i] = load_counter(&b, nir_iadd_imm(&b, off, 4 * (i - 1)));
    nir_loop* loop = nir_push_loop(&b);
    nir_phi_instr* phi[5];
    for (unsigned i = 0; i <= width; i++) {
        phi[i] = nir_phi_instr_create(s);
        nir_def_init(&phi[i]->instr, &phi[i]->def, 1, 32);
        nir_builder_instr_insert(&b, &phi[i]->instr);
    }
    nir_if* stop = nir_push_if(&b, nir_ieq_imm(&b, &phi[0]->def, 0));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, stop);
    nir_def* next[5];
    for (unsigned i = 1; i <= width; i++) {
        nir_def* v = &phi[i]->def;
        next[i] = nir_fadd(&b, v, nir_shuffle_xor(&b, v, &phi[0]->def));
    }
    next[0] = nir_ushr_imm(&b, &phi[0]->def, 1);
    nir_pop_loop(&b, loop);
    for (unsigned i = 0; i <= width; i++) {
        nir_phi_instr_add_src(phi[i], nir_loop_predecessor_block(loop), initial[i]);
        nir_phi_instr_add_src(phi[i], nir_loop_last_block(loop), next[i]);
        if (i) store_counter(&b, nir_iadd_imm(&b, off, 4 * (i - 1)), &phi[i]->def);
    }

    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned issued = 0, pending = 0, consumed = 0, bar[256] = {0};
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        const uint32_t* w = be.bin + i;
        unsigned op = w[0] & 0x1ff, wait = (w[3] >> 20) & 63;
        if (op == 0x189) {
            unsigned wr = (w[3] >> 14) & 7, rd = (w[3] >> 17) & 7;
            unsigned dst = (w[0] >> 16) & 255;
            CK(wr >= 1 && wr <= 5 && !(pending & (1u << wr)));
            CK(!bar[dst] && !(wait & pending));
            CK(issued ? rd == 0 : (wait & 32) && rd == 5);
            bar[dst] = 1u << wr;
            pending |= bar[dst];
            issued++;
        } else if (op == 0x021) {
            unsigned need = bar[w[0] >> 24] | bar[w[1] & 255];
            CK(issued == width && (pending & need) && (wait & need) == need);
            pending &= ~need;
            consumed++;
        }
    }
    CK(issued == width && consumed == width && pending == 0);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_imma8_load(bool vol, bool dependent, bool store) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = 32;
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 4);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* one = nir_imm_int(&b, 1);
    nir_def* v = tid;
    for (unsigned i = 0; i < 6; i++) {
        nir_intrinsic_instr* dot = nir_intrinsic_instr_create(s, nir_intrinsic_imma8);
        nir_def* args[] = {v, tid, tid, tid, tid, tid, zero, one};
        for (unsigned j = 0; j < 8; j++) dot->src[j] = nir_src_for_ssa(args[j]);
        nir_def_init(&dot->instr, &dot->def, 4, 32);
        nir_builder_instr_insert(&b, &dot->instr);
        v = nir_channel(&b, &dot->def, 0);
    }
    if (store) store_counter(&b, off, v);
    nir_def* addr = nir_iadd_imm(&b, dependent ? nir_iand_imm(&b, v, 124) : off, 128);
    nir_def* data = nir_load_ssbo(&b, 1, 32, one, addr, .align_mul = 4,
        .access = ACCESS_NON_WRITEABLE | (vol ? ACCESS_VOLATILE : ACCESS_CAN_REORDER));
    store_counter(&b, off, nir_iadd(&b, v, data));

    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned dots = 0, loads = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        unsigned op = be.bin[i] & 0x1ff;
        if (op == 0x037) dots++;
        if (op == 0x181) {
            CK(dots == (vol || dependent || store ? 6 : 4));
            loads++;
        }
    }
    CK(dots == 6 && loads == 1);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_load_groups(bool separate, int volatile_load) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 4);
    nir_def* other = separate ? nir_imul_imm(&b, nir_iand_imm(&b, tid, 3), 4) : off;
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* a = nir_b2i32(&b, nir_ilt_imm(&b, tid, 5));
    nir_def* c = nir_b2i32(&b, nir_ige_imm(&b, tid, 1));
    nir_def* ok = nir_iand(&b, nir_ine_imm(&b, a, 0), nir_ine_imm(&b, c, 0));
    nir_if* branch = nir_push_if(&b, ok);
    nir_def* val[8];
    for (unsigned i = 0; i < 8; i++) {
        nir_def* addr = nir_iadd_imm(&b, i < 4 ? off : other, 4 * (i % 4));
        val[i] = nir_load_ssbo(&b, 1, 32, nir_imm_int(&b, 1 + i / 4), addr,
            .align_mul = 4, .access = ACCESS_NON_WRITEABLE |
                ((int)i == volatile_load ? ACCESS_VOLATILE : ACCESS_CAN_REORDER));
    }
    nir_push_else(&b, branch);
    nir_pop_if(&b, branch);
    for (unsigned i = 0; i < 8; i++) val[i] = nir_if_phi(&b, val[i], zero);
    for (unsigned i = 0; i < 8; i++)
        store_counter(&b, nir_iadd_imm(&b, off, 32 * i), val[i]);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned loads = 0, boundaries = 0, consumers = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        unsigned op = be.bin[i] & 0x1ff;
        unsigned wait = (be.bin[i + 3] >> 20) & 0x20;
        if (op == 0x181) loads++;
        if (loads == 4 && op == 0x025) {
            CK(wait == (separate || volatile_load >= 0 ? 0x20 : 0));
            boundaries++;
        }
        if (loads == 8 && op == 0x007 && !consumers) {
            CK(wait == 0x20);
            consumers++;
        }
    }
    CK(loads == 8 && boundaries == 1 && consumers == 1);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void check_f2i_uses(nir_shader* s, const struct nv_be_result* be, void* user) {
    (void)be;
    nir_foreach_function_impl(impl, s) {
        nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_alu) continue;
                nir_alu_instr* a = nir_instr_as_alu(instr);
                if (a->op != nir_op_f2i32_rtne) continue;
                nir_src* src = &a->src[0].src;
                CK(list_is_singular(&src->ssa->uses));
                CK(src->ssa->uses.next == &src->use_link);
                (*(unsigned*)user)++;
            }
        }
    }
}

static void test_tanh_saturation(void) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 4);
    store_counter(&b, off, nir_ftanh(&b, load_counter(&b, off)));
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    float data[] = {-32.f, -9.010914f, -1.f, -0.25f, 0.25f, 1.f, 9.010914f, 32.f};
    uint64_t va = 0x10000;
    uint8_t cb[NV_CB0_SIZE] = {0};
    memcpy(cb + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {.code = be.bin, .ninstr = be.bin_words / 4,
        .num_gprs = be.meta.num_gprs, .cb0 = cb, .cb0_size = sizeof(cb),
        .nmem = 1, .block = {8, 1, 1}, .mem = {{va, (uint8_t*)data, sizeof(data)}}};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    CK(e && !nv_emu_run_cta(e, (uint32_t[3]){0}, err, sizeof(err)));
    CK(data[0] == -1.f && data[1] == -1.f && data[6] == 1.f && data[7] == 1.f);
    CK(data[4] > 0.24491f && data[4] < 0.24493f && data[3] == -data[4]);
    CK(data[5] > 0.76158f && data[5] < 0.76161f && data[2] == -data[5]);
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_f2i_uses(void) {
    nir_shader* s = new_shader();
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 4);
    nir_def* x = nir_fmul_imm(&b, load_counter(&b, off), 1.5f);
    store_counter(&b, off, nir_f2i32(&b, nir_fround_even(&b, x)));
    unsigned hits = 0;
    struct nv_be_result be;
    char err[1024] = {0};
    nv_be_set_test_hook(check_f2i_uses, &hits);
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    nv_be_set_test_hook(NULL, NULL);
    CK(hits == 1);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_mask_pack(uint32_t mask, uint32_t inv, bool extra, bool swap) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* x = nir_imul_imm(&b, tid, 0x91e5fdb3u);
    nir_def* y = nir_iadd_imm(&b, tid, 0x12345678);
    nir_def* a = nir_iand(&b, nir_imm_int(&b, mask), x);
    nir_def* c = nir_iand_imm(&b, y, inv);
    store_counter(&b, off, swap ? nir_ior(&b, c, a) : nir_ior(&b, a, c));
    if (extra) store_counter(&b, nir_iadd_imm(&b, off, 4), a);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned packed = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4)
        if ((be.bin[i] & 0x1ff) == 0x012 && ((be.bin[i+2] >> 8) & 255) == 0xe2)
            packed++;
    CK(packed == (!extra && inv == ~mask));
    uint32_t data[8][2] = {0};
    uint64_t va = 0x10000;
    uint8_t cb[NV_CB0_SIZE] = {0};
    memcpy(cb + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {.code = be.bin, .ninstr = be.bin_words / 4,
        .num_gprs = be.meta.num_gprs, .cb0 = cb, .cb0_size = sizeof(cb), .nmem = 1, .block = {8,1,1}};
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    CK(e && !nv_emu_run_cta(e, (uint32_t[3]){0}, err, sizeof(err)));
    for (unsigned i = 0; i < 8; i++) {
        unsigned lo = i * 0x91e5fdb3u & mask;
        CK(data[i][0] == (lo | ((i + 0x12345678u) & inv)));
        if (extra) CK(data[i][1] == lo);
    }
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_imma_fragments(bool live_a, bool split_b, bool extra_b, bool nonzero) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* vec = nir_load_ssbo(&b, 2, 32, nir_imm_int(&b, 1), off, .align_mul = 8,
        .access = ACCESS_NON_WRITEABLE | ACCESS_CAN_REORDER);
    nir_def* lo = nir_channel(&b, vec, 0);
    nir_def* hi = nir_channel(&b, vec, 1);
    nir_def* a[8];
    for (int i = 1; i < 8; i++) a[i] = nir_iadd_imm(&b, tid, 100 + i);
    a[0] = nir_iand_imm(&b, nir_imul_imm(&b, tid, 12345), 0x0f0f0f0f);
    nir_def* acc = nir_imm_int(&b, nonzero);
    nir_def* d[2];
    for (int i = 0; i < 2; i++) {
        nir_intrinsic_instr* dot = nir_intrinsic_instr_create(s, nir_intrinsic_imma);
        for (int j = 0; j < 4; j++) dot->src[j] = nir_src_for_ssa(a[4*i+j]);
        dot->src[4] = nir_src_for_ssa(i && split_b ? hi : lo);
        dot->src[5] = nir_src_for_ssa(i && split_b ? lo : hi);
        dot->src[6] = nir_src_for_ssa(acc);
        nir_def_init(&dot->instr, &dot->def, 4, 32);
        nir_builder_instr_insert(&b, &dot->instr);
        d[i] = &dot->def;
    }
    nir_def* out = nir_iadd(&b, nir_channel(&b, d[0], 0), nir_channel(&b, d[1], 0));
    if (live_a) out = nir_iadd(&b, out, a[3]);
    if (extra_b) store_counter(&b, nir_iadd_imm(&b, off, 4), hi);
    store_counter(&b, off, out);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned dots = 0, loads = 0, base = 255;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        unsigned op = be.bin[i] & 0x1ff;
        unsigned dst = (be.bin[i] >> 16) & 255;
        if (op == 0x181) { loads++; base = dst; }
        if (op != 0x037) continue;
        unsigned ar = be.bin[i] >> 24, br = be.bin[i+1] & 255;
        if (!dots && !nonzero) {
            CK(i >= 4 && (be.bin[i-4] & 0x1ff) == 0x012);
            CK(((be.bin[i-4] >> 16) & 255) == ar);
            CK(((be.bin[i-1] >> 9) & 15) == (live_a || split_b ? 6 : 7));
        }
        bool compact = !live_a && !split_b && !nonzero;
        CK(((be.bin[i+3] >> 9) & 15) == (compact ? (dots ? 11 : 8) : 11));
        CK(((be.bin[i+3] >> 26) & 15) == (compact && !dots ? 2 : 0));
        if (compact && dots) {
            CK(i + 7 < be.bin_words && (be.bin[i+4] & 0xfff) == 0x918);
            CK(((be.bin[i+7] >> 9) & 31) == 13);
        }
        CK((dst == ar) == (!nonzero && !split_b && (dots || !live_a)));
        CK((br == base) == (!split_b && !extra_b && !nonzero));
        dots++;
    }
    CK(dots == 2 && loads == 1);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_last_block_write(void) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* initial = nir_imm_int(&b, 100);
    nir_if* branch = nir_push_if(&b, nir_ine_imm(&b, tid, 0));
    nir_def* next = nir_iadd_imm(&b, tid, 1);
    store_counter(&b, off, next);
    nir_pop_if(&b, branch);
    nir_def* result = nir_if_phi(&b, next, initial);
    store_counter(&b, nir_iadd_imm(&b, off, 4), result);

    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    uint32_t data[8][2] = {{0}};
    uint8_t cb[NV_CB0_SIZE] = {0};
    uint64_t va = 0x10000;
    memcpy(cb + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {.code = be.bin, .ninstr = be.bin_words / 4,
        .num_gprs = be.meta.num_gprs, .cb0 = cb, .cb0_size = sizeof(cb), .nmem = 1, .block = {8,1,1}};
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    CK(e && nv_emu_run_cta(e, (uint32_t[3]){0}, err, sizeof(err)) == 0);
    for (unsigned i = 0; i < 8; i++) {
        CK(data[i][0] == (i ? i + 1 : 0));
        CK(data[i][1] == (i ? i + 1 : 100));
    }
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_mixed_fragments(bool live_a, unsigned variant) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* base = nir_load_ssbo_address(&b, 1, 64, nir_imm_int(&b, 1), zero);
    nir_def* sum = zero;
    for (unsigned i = 0; i < 2; i++) {
        nir_def* v = nir_load_global_offset(&b, 4, 32, base, nir_iadd_imm(&b, off, 256 * i),
            .align_mul = 16, .access = ACCESS_NON_WRITEABLE | ACCESS_CAN_REORDER);
        nir_intrinsic_instr* dot = nir_intrinsic_instr_create(s, i ? nir_intrinsic_imma8 : nir_intrinsic_imma);
        nir_def* a[4];
        for (unsigned j = 0; j < 4; j++) {
            a[j] = nir_ixor(&b, nir_channel(&b, v, j), tid);
            dot->src[j] = nir_src_for_ssa(a[j]);
        }
        /* Duplicating B forces a window copy over the cached load address. */
        dot->src[4] = nir_src_for_ssa(tid);
        dot->src[5] = nir_src_for_ssa(tid);
        dot->src[6] = nir_src_for_ssa(zero);
        if (i) dot->src[7] = nir_src_for_ssa(nir_imm_int(&b, variant));
        nir_def_init(&dot->instr, &dot->def, 4, 32);
        nir_builder_instr_insert(&b, &dot->instr);
        sum = nir_iadd(&b, sum, nir_channel(&b, &dot->def, 0));
        if (live_a) sum = nir_iadd(&b, sum, a[3]);
        store_counter(&b, nir_iadd_imm(&b, off, 4 * i), sum);
    }
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned dots = 0, loads = 0, addr = 255, cached = 255;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        unsigned op = be.bin[i] & 0x1ff;
        unsigned dst = (be.bin[i] >> 16) & 255, ar = be.bin[i] >> 24;
        if (op == 0x025) addr = dst;
        if (op == 0x181) {
            CK(loads == dots && addr == ar && !(ar & 1) && !(dst & 3));
            cached = ar;
            loads++;
        }
        if (op != 0x037) continue;
        CK(loads == dots + 1 && !(dst & 3) && !(ar & 3));
        CK((be.bin[i + 1] & 255) == cached);
        CK((dst == ar) == (dots == 1 && variant == 1 && !live_a));
        addr = 255;
        dots++;
    }
    CK(dots == 2 && loads == 2);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static unsigned test_loop_update(unsigned mode) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = 32;
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* initial = nir_iadd_imm(&b, tid, 100);
    nir_def* limit = load_counter(&b, off);
    nir_if* enter = nir_push_if(&b, nir_ine_imm(&b, tid, 0));
    nir_loop* loop = nir_push_loop(&b);
    nir_phi_instr* val = nir_phi_instr_create(s);
    nir_def_init(&val->instr, &val->def, 1, 32);
    nir_builder_instr_insert(&b, &val->instr);
    nir_phi_instr* count = nir_phi_instr_create(s);
    nir_def_init(&count->instr, &count->def, 1, 32);
    nir_builder_instr_insert(&b, &count->instr);
    nir_def* next = nir_iadd_imm(&b, &count->def, 1);
    nir_def* fresh = nir_iadd(&b, tid, next);
    nir_if* outer = nir_push_if(&b, nir_ilt(&b, &count->def, nir_iand_imm(&b, tid, 3)));
    nir_if* inner = nir_push_if(&b, nir_ieq_imm(&b, &count->def, 1));
    if (mode == 4) store_counter(&b, nir_iadd_imm(&b, off, 4), fresh);
    nir_push_else(&b, inner);
    nir_pop_if(&b, inner);
    nir_def* v = nir_if_phi(&b, fresh, &val->def);
    if (mode == 2) store_counter(&b, nir_iadd_imm(&b, off, 4), v);
    nir_push_else(&b, outer);
    nir_pop_if(&b, outer);
    nir_def* merged = nir_if_phi(&b, v, &val->def);
    if (mode == 3) store_counter(&b, nir_iadd_imm(&b, off, 4), merged);
    if (mode == 1) store_counter(&b, nir_iadd_imm(&b, off, 4), &val->def);
    nir_if* stop = nir_push_if(&b, nir_ieq(&b, next, limit));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, stop);
    nir_pop_loop(&b, loop);
    nir_phi_instr_add_src(val, nir_loop_predecessor_block(loop), initial);
    nir_phi_instr_add_src(val, nir_loop_last_block(loop), merged);
    nir_phi_instr_add_src(count, nir_loop_predecessor_block(loop), zero);
    nir_phi_instr_add_src(count, nir_loop_last_block(loop), next);
    nir_push_else(&b, enter);
    nir_pop_if(&b, enter);
    nir_def* result = nir_if_phi(&b, merged, initial);
    store_counter(&b, off, result);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned moves = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4)
        moves += (be.bin[i] & 0x1ff) == 0x002;
    uint32_t data[32][2] = {{0}};
    for (unsigned k = 0; k < 32; k++) data[k][0] = 1 + k % 5;
    uint8_t cb0[NV_CB0_SIZE] = {0};
    uint64_t va = 0x10000;
    memcpy(cb0 + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {.code = be.bin, .ninstr = be.bin_words / 4,
        .num_gprs = be.meta.num_gprs, .cb0 = cb0, .cb0_size = sizeof(cb0), .nmem = 1, .block = {32,1,1}};
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    const uint32_t cta[3] = {0};
    CK(e && nv_emu_run_cta(e, cta, err, sizeof(err)) == 0);
    for (unsigned i = 0; i < 32; i++) {
        unsigned expected = i + ((i & 3) >= 2 && i % 5 >= 1 ? 2 : 100);
        CK(data[i][0] == expected);
        if (mode == 1) CK(data[i][1] == (i ? (i % 5 >= 2 ? expected : i + 100) : 0));
        if (mode == 3) CK(data[i][1] == (i ? expected : 0));
        if (mode == 4) CK(data[i][1] == (expected == i + 2 ? expected : 0));
        if (mode == 2) CK(data[i][1] == ((i & 3) ? expected : 0));
    }
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
    return moves;
}

static void test_mixed_address_cache(unsigned n, unsigned gprs, bool reuse) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* base = nir_load_ssbo_address(&b, 1, 64, nir_imm_int(&b, 1), zero);
    nir_def* live[5];
    for (unsigned i = 0; i < n; i++) live[i] = nir_ixor(&b, tid, nir_imm_int(&b, 100 + i));
    nir_def* v[4];
    for (unsigned i = 0; i < 4; i++) {
        nir_def* addr = nir_imul_imm(&b, tid, 16 * (i + 1));
        v[i] = nir_load_global_offset(&b, 4, 32, base, addr, .align_mul = 16,
                                      .access = ACCESS_NON_WRITEABLE | ACCESS_CAN_REORDER);
    }
    nir_def* sum = zero;
    for (unsigned i = 0; i < 2; i++) {
        nir_intrinsic_instr* dot =
            nir_intrinsic_instr_create(s, i ? nir_intrinsic_imma8 : nir_intrinsic_imma);
        for (unsigned j = 0; j < 4; j++) {
            nir_def* a = nir_ixor(&b, nir_channel(&b, v[2 * i], j), nir_channel(&b, v[2 * i + 1], j));
            dot->src[j] = nir_src_for_ssa(a);
        }
        dot->src[4] = nir_src_for_ssa(tid);
        dot->src[5] = nir_src_for_ssa(tid);
        dot->src[6] = nir_src_for_ssa(zero);
        if (i) dot->src[7] = nir_src_for_ssa(nir_imm_int(&b, 1));
        nir_def_init(&dot->instr, &dot->def, 4, 32);
        nir_builder_instr_insert(&b, &dot->instr);
        sum = nir_iadd(&b, sum, nir_channel(&b, &dot->def, 0));
    }
    for (unsigned i = 0; i < n; i++) sum = nir_iadd(&b, sum, live[i]);
    store_counter(&b, off, sum);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned addr[4], count = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        if ((be.bin[i] & 0x1ff) != 0x181) continue;
        CK(count < 4);
        addr[count++] = be.bin[i] >> 24;
    }
    CK(count == 4 && be.meta.num_gprs == gprs);
    CK(addr[3] != addr[0] && addr[3] != addr[2]);
    CK((addr[3] == addr[1]) == reuse);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_lex_select(bool advance, bool extra, bool flip) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* off = nir_imul_imm(&b, tid, 16);
    nir_def* x = load_counter(&b, off);
    nir_def* y = load_counter(&b, nir_iadd_imm(&b, off, 4));
    nir_def* i = load_counter(&b, nir_iadd_imm(&b, off, 8));
    nir_def* j = load_counter(&b, nir_iadd_imm(&b, off, 12));
    nir_def* one = nir_imm_int(&b, 1);
    nir_def* gt = nir_flt32(&b, y, x);
    nir_def* eq = nir_feq32(&b, x, y);
    if (advance) i = nir_iadd(&b, i, one);
    nir_def* lt = nir_ilt32(&b, i, j);
    nir_def* take = nir_ior(&b, gt, nir_iand(&b, eq, lt));
    nir_def* val = nir_b32csel(&b, take, x, y);
    nir_def* idx = nir_b32csel(&b, take, flip ? j : i, flip ? i : j);
    store_counter(&b, off, val);
    store_counter(&b, nir_iadd_imm(&b, off, 4), idx);
    if (extra) store_counter(&b, nir_iadd_imm(&b, off, 8), eq);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned fused = 0;
    for (unsigned z = 0; z < be.bin_words; z += 4)
        if ((be.bin[z] & 511) == 11 && ((be.bin[z + 2] >> 10) & 3) == 1) fused++;
    CK(fused == (!extra && !flip));
    uint32_t data[8][4] = {{0x40000000, 0x3f800000, 3, 1}, {0x3f800000, 0x40000000, 1, 4},
                           {0x80000000, 0, 0xfffffffe, 1}, {0, 0x80000000, 3, 1},
                           {0x7fc01011, 0x3f800000, 1, 2}, {0x7f800000, 0x7fc04321, 2, 1},
                           {0x7f800000, 0x7f800000, 1, 2}, {0xff800000, 0xff800000, 1, 5}};
    uint32_t expected[8][3];
    for (unsigned z = 0; z < 8; z++) {
        float a, bv;
        memcpy(&a, &data[z][0], 4);
        memcpy(&bv, &data[z][1], 4);
        uint32_t u = data[z][2] + advance, v = data[z][3];
        bool pick = a > bv || (a == bv && (int32_t)u < (int32_t)v);
        expected[z][0] = data[z][!pick];
        expected[z][1] = pick != flip ? u : v;
        expected[z][2] = a == bv ? ~0u : 0;
    }
    uint64_t va = 0x10000;
    uint8_t cb[NV_CB0_SIZE] = {0};
    memcpy(cb + NV_SSBO_BASE_OFF, &va, sizeof(va));
    struct nv_emu_env env = {.code = be.bin,
                             .ninstr = be.bin_words / 4,
                             .num_gprs = be.meta.num_gprs,
                             .cb0 = cb,
                             .cb0_size = sizeof(cb),
                             .nmem = 1,
                             .block = {8, 1, 1}};
    env.mem[0] = (struct nv_emu_mem){va, (uint8_t*)data, sizeof(data)};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    CK(e && !nv_emu_run_cta(e, (uint32_t[3]){0}, err, sizeof(err)));
    for (unsigned z = 0; z < 8; z++) CK(!memcmp(data[z], expected[z], extra ? 12 : 8));
    nv_emu_destroy(e);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_byte_stripes(unsigned mode) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* one = nir_imm_int(&b, 1);
    nir_def* limit = nir_imm_int(&b, mode == 1 ? 31 : 32);
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* base = nir_imul_imm(&b, tid, mode == 2 ? 256 : 512);
    nir_def* data[3];
    for (unsigned i = 0; i < 3; i++)
        data[i] = nir_imul_imm(&b, tid, 210 + 2 * i + (mode == 3));
    nir_def* scales = nir_imul_imm(&b, tid, 8);
    nir_loop* loop = nir_push_loop(&b);
    loop->control = nir_loop_control_dont_unroll;
    nir_phi_instr* phi = nir_phi_instr_create(s);
    nir_def_init(&phi->instr, &phi->def, 1, 32);
    nir_def* iv = &phi->def;
    nir_def* group = nir_ishr_imm(&b, iv, 4);
    nir_def* addr[7];
    for (unsigned i = 0; i < 3; i++)
        addr[i] = nir_iadd(&b, data[i], iv);
    for (unsigned i = 0; i < 4; i++)
        addr[3 + i] = nir_iadd(&b, scales, i ? nir_iadd_imm(&b, group, 2 * i) : group);
    nir_def* v[7];
    for (unsigned i = 0; i < 7; i++) {
        v[i] = nir_load_ssbo(&b, 1, 32, one, addr[i], .align_mul = 1,
                             .access = ACCESS_NON_WRITEABLE | ACCESS_CAN_REORDER);
        if (i >= 3) v[i] = nir_ishr_imm(&b, nir_ishl_imm(&b, v[i], 24), 24);
    }
    nir_def* first = nir_iadd(&b, base, nir_imul_imm(&b, iv, 4));
    for (unsigned i = 0; i < 4; i++) {
        nir_def* offset = i ? nir_iadd_imm(&b, first, i * 128) : nir_iand_imm(&b, first, -4);
        nir_def* value = nir_iadd(&b, v[i % 3], mode == 4 && i == 1 ? iv : v[i + 3]);
        nir_store_ssbo(&b, value, zero, offset, .write_mask = 1, .align_mul = 4,
                       .access = mode == 5 ? ACCESS_VOLATILE : 0);
    }
    nir_def* next = nir_iadd(&b, iv, one);
    nir_if* done = nir_push_if(&b, nir_ige(&b, next, limit));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, done);
    nir_pop_loop(&b, loop);
    nir_phi_instr_add_src(phi, nir_loop_predecessor_block(loop), zero);
    nir_phi_instr_add_src(phi, nir_loop_last_block(loop), next);
    nir_instr_insert(nir_before_block(nir_loop_first_block(loop)), &phi->instr);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned stores = 0, loads = 0, scales_read = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        const uint32_t* w = be.bin + i;
        if ((w[0] & 511) == 0x181) {
            loads++;
            scales_read += nv_get_field(w, 73, 76) == 1;
        }
        if ((w[0] & 511) != 0x186) continue;
        if (!mode) CK(nv_get_field(w, 40, 64) == 128 * (stores % 4) + 4 * (stores / 4));
        stores++;
    }
    CK(stores == (mode ? 4 : 8));
    if (!mode) CK(loads == 10 && scales_read == 4);
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_byte_loop(unsigned mode) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[1] = 1;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* one = nir_imm_int(&b, 1);
    nir_def* out = nir_imul_imm(&b, tid, 16);
    nir_loop* loop = nir_push_loop(&b);
    nir_phi_instr* iv = nir_phi_instr_create(s);
    nir_def_init(&iv->instr, &iv->def, 1, 32);
    nir_builder_instr_insert(&b, &iv->instr);
    nir_def* addr = nir_iadd(&b, tid, &iv->def);
    for (unsigned i = 0; i < 4; i++) {
        unsigned access = ACCESS_NON_WRITEABLE | ACCESS_CAN_REORDER;
        if (mode == 1 && i == 3) access = ACCESS_VOLATILE;
        if (mode == 2 && i == 3) access = ACCESS_NON_WRITEABLE;
        nir_def* v =
            nir_load_ssbo(&b, 1, 32, one, nir_iadd_imm(&b, addr, i), .align_mul = 1, .access = access);
        if (mode == 5 && i == 0) addr = v;
        nir_def* value = nir_ishr_imm(&b, nir_ishl_imm(&b, v, 24), 24);
        if (mode == 6) value = nir_iadd(&b, value, v);
        nir_store_ssbo(&b, value, mode == 3 ? one : zero, nir_iadd_imm(&b, out, i * 4), .write_mask = 1,
                       .align_mul = 4, .access = mode == 4 ? ACCESS_VOLATILE : 0);
    }
    nir_def* next = nir_iadd_imm(&b, &iv->def, 1);
    nir_if* done = nir_push_if(&b, nir_ige(&b, next, nir_iadd_imm(&b, tid, 1)));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, done);
    nir_pop_loop(&b, loop);
    nir_phi_instr_add_src(iv, nir_loop_predecessor_block(loop), zero);
    nir_phi_instr_add_src(iv, nir_loop_last_block(loop), next);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned loads = 0, before_store = 0, stores = 0, signed_loads = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        if ((be.bin[i] & 511) == 0x186) stores++;
        if ((be.bin[i] & 511) != 0x181) continue;
        loads++;
        before_store += !stores;
        signed_loads += ((be.bin[i + 2] >> 9) & 7) == 1;
    }
    CK(loads == 4 && stores == 4);
    CK(before_store == (mode == 0 || mode == 6 ? 4 : 1));
    CK(signed_loads == (mode == 0 ? 4 : 0));
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_quant_prefetch(unsigned mode) {
    static nv_asm a;
    nv_asm_init(&a);
    nv_ctrl alu = nv_ctrl_none();
    alu.delay = 6;
    nv_imma(a.w[a.n++], 64, 12, 16, NV_RZ, NV_IMMA_16832, NV_IMMA_U8, NV_IMMA_S8, 0, 1, 0, alu);
    for (unsigned i = 0; i < 14; i++) nv_mov(a.w[a.n++], 20, nv_gpr(19), alu);
    nv_ctrl load = alu, cvt = alu, wait = alu;
    load.wr_bar = cvt.wr_bar = cvt.rd_bar = 5;
    load.rd_bar = 0;
    wait.wt_mask = 32;
    unsigned start = a.n;
    nv_ldg(a.w[a.n++], 32, nv_gpr(6), 1, nv_ugpr64(4), 0, NV_MT_B128, NV_ORD_WEAK, NV_EV_NORMAL, 0, load);
    for (unsigned i = 0; i < 4; i++) {
        nv_fmul(a.w[a.n++], 31, nv_gpr(32 + i), nv_gpr(30), 0, 0, NV_RND_NEAREST, i ? alu : wait);
        nv_f2i(a.w[a.n++], 36 + i, nv_gpr(31), 1, 32, 32, NV_RND_NEAREST, 0, cvt);
        nv_iadd3(a.w[a.n++], 31, nv_gpr(36 + i), nv_imm(0x80808080), nv_zero(), wait);
        nv_lop3(a.w[a.n++], 36 + i, nv_gpr(31), nv_imm(0x80808080), nv_zero(), 0x3c, nv_pt(), alu);
    }
    nv_ldg(a.w[a.n++], 40, nv_gpr(6), 1, nv_ugpr64(4), 16, NV_MT_B128, NV_ORD_WEAK, NV_EV_NORMAL, 0, load);
    nv_fmul(a.w[a.n++], 26, nv_gpr(40), nv_gpr(30), 0, 0, NV_RND_NEAREST, wait);
    uint32_t (*w)[4] = a.w + start;
    if (mode == 1) a.label_at[a.nlabel++] = (start + 6) * 4;
    if (mode == 2) nv_set_field(w[1], 32, 40, 43);
    if (mode == 3) nv_set_field(w[4], 16, 24, 7);
    if (mode == 4) nv_set_field(w[17], 40, 64, 32);
    if (mode == 5) nv_set_field(w[2], 113, 116, 7);
    if (mode == 6) nv_set_field(w[18], 116, 122, 33);
    if (mode == 7) nv_set_field(w[17], 77, 81, NV_ORD_GPU);
    if (mode == 8) nv_set_field(w[17], 24, 32, 8);
    if (mode == 9) nv_set_field(w[8], 16, 24, 42);
    if (mode == 10) nv_set_field(w[-1], 105, 109, 1);
    if (mode == 11) nv_set_field(w[17], 73, 76, NV_MT_B64);
    if (mode == 12) nv_set_field(w[17], 90, 91, 0);
    if (mode == 13) nv_set_field(w[17], 72, 73, 0);
    if (mode == 14) a.patch[a.npatch++].instr = start + 17;
    if (mode == 15) nv_set_field(w[2], 32, 40, 41);
    if (mode == 16) nv_set_field(w[16], 81, 84, 0);
    if (mode == 17) nv_set_field(w[1], 122, 126, 1);
    if (mode == 18 || mode == 19) {
        load.wr_bar = 4;
        nv_ldg(w[-14], 48, nv_gpr(8), 1, nv_ugpr64(4), 0, NV_MT_B128, NV_ORD_WEAK, NV_EV_NORMAL, 0, load);
        nv_set_field(w[-13], 116, 122, mode == 18 ? 1 : 17);
    }
    if (mode == 20) {
        nv_set_field(w[17], 16, 24, 32);
        nv_set_field(w[18], 24, 32, 32);
    }
    if (mode == 21) {
        nv_set_field(w[0], 24, 32, 39);
        nv_set_field(w[17], 24, 32, 39);
    }
    if (mode == 22) {
        nv_set_field(w[-1], 0, 16, 0x7625);
        nv_set_field(w[-1], 16, 24, 40);
    }
    if (mode == 23) a.label_at[a.nlabel++] = (start + 18) * 4;
    if (mode == 24) a.patch[a.npatch++].instr = start + 18;
    if (mode == 25) nv_set_field(w[18], 122, 126, 1);
    if (mode == 26) nv_set_field(w[18], 105, 109, 5);
    uint32_t expected[19][4];
    memcpy(expected, w, sizeof expected);
    if (!mode || mode == 19) {
        memmove(expected + 2, expected + 1, 16 * sizeof expected[0]);
        memcpy(expected[1], w[17], sizeof expected[1]);
        nv_set_field(expected[1], 110, 113, 4);
        nv_set_field(expected[18], 116, 122, 16);
    }
    nv_retime_straight(&a);
    CK(!memcmp(expected, w, sizeof expected));
}

static void test_u8_weights(unsigned mode) {
    static nv_asm a;
    nv_asm_init(&a);
    nv_ctrl c = nv_ctrl_none();
    c.delay = 6;
    for (unsigned i = 0; i < 6; i++)
        nv_ldg(a.w[a.n++], 32 + 2*i, nv_gpr(mode == 1 && i == 2 ? 10 : 8), 1, nv_ugpr64(4),
               i * 256, NV_MT_B64, mode == 2 && !i ? NV_ORD_GPU : NV_ORD_WEAK, NV_EV_NORMAL, 0, c);
    for (unsigned i = 0; i < 2; i++)
        nv_ldg(a.w[a.n++], 44 + 4*i, nv_gpr(12), 1, nv_ugpr64(4), 16*i, NV_MT_B128, NV_ORD_WEAK, NV_EV_NORMAL, 0, c);
    nv_lds(a.w[a.n++], 52, nv_gpr(14), 0, mode == 3 ? NV_MT_B32 : NV_MT_B64, c);
    static const unsigned use[] = {41, 32, 42, 36};
    for (unsigned i = 0; i < 4; i++)
        nv_lop3(a.w[a.n++], 56 + i, nv_gpr(mode == 4 && i == 3 ? 32 : use[i]), nv_imm(15),
                nv_gpr(55 + i), 0xe2, nv_pt(), c);
    for (unsigned i = 0; i < 2; i++) {
        if (mode == 5 && i) a.label_at[a.nlabel++] = a.n * 4;
        nv_imma(a.w[a.n++], 64 + 4*i, 56, 52, NV_RZ, NV_IMMA_16832,
                mode == 6 && i ? NV_IMMA_S8 : NV_IMMA_U8, NV_IMMA_S8, 0, 1, 0, c);
    }
    nv_ldg(a.w[a.n++], 72, nv_gpr(8), 1, nv_ugpr64(4), 1536,
           mode == 7 ? NV_MT_B128 : NV_MT_B64, NV_ORD_WEAK, NV_EV_NORMAL, 0, c);
    nv_schedule_runs(&a);
    static const unsigned order[] = {40, 32, 42, 36, 34, 38};
    static const unsigned bars[] = {1, 2, 3, 3, 4, 4, 4, 4, 5};
    static const unsigned waits[] = {2, 4, 8, 0};
    for (unsigned i = 0; i < 9; i++) {
        if (i < 6) CK(nv_get_field(a.w[i], 16, 24) == (mode ? 32 + 2*i : order[i]));
        CK(nv_get_field(a.w[i], 113, 116) == 0);
        if (!mode) CK(nv_get_field(a.w[i], 110, 113) == bars[i]);
    }
    if (!mode) for (unsigned i = 0; i < 4; i++) CK(nv_get_field(a.w[i + 9], 116, 122) == waits[i]);
}

static void test_weight_order(unsigned mode) {
    static nv_asm a;
    nv_asm_init(&a);
    nv_ctrl c = nv_ctrl_none();
    c.delay = 6;
    for (unsigned t = 0; t < 2; t++) {
        unsigned r = 6 + 2 * t;
        nv_imad_wide(a.w[a.n++], r, nv_gpr(2 + t), nv_gpr(4), nv_cb(0, 0x210), 0, c);
        nv_iadd3(a.w[a.n++], r + 1, nv_gpr(r + 1), nv_cb(0, 0x214), nv_zero(), c);
        for (unsigned i = 0; i < (t ? 8 : 2); i++) {
            unsigned base = mode == 1 && i == 7 ? 6 : r;
            nv_ldg(a.w[a.n++], t ? 32 + 2 * i : 24 + 4 * i, nv_gpr(base), 1, nv_ugpr64(4),
                   i * 256, t ? NV_MT_B64 : NV_MT_B128, NV_ORD_WEAK, NV_EV_NORMAL, 0, c);
        }
    }
    nv_imad(a.w[a.n++], 10, nv_gpr(3), nv_imm(8), nv_zero(), 0, c);
    nv_lds(a.w[a.n++], 48, nv_gpr(10), 0, mode == 2 ? NV_MT_B32 : NV_MT_B64, c);
    for (unsigned i = 0; i < 4; i++)
        nv_lop3(a.w[a.n++], 52 + i, nv_gpr(32 + i), nv_imm(0x0f0f0f0f), nv_zero(), 0xc0, nv_pt(), c);
    c.delay = mode == 3 ? 7 : 8;
    if (mode == 4) a.label_at[a.nlabel++] = a.n * 4;
    nv_imma(a.w[a.n++], 52, 52, 48, NV_RZ, NV_IMMA_16864, NV_IMMA_U4, NV_IMMA_S4, 0, 1, 0, c);
    nv_schedule_runs(&a);
    CK(nv_get_field(a.w[0], 16, 24) == (mode ? 6 : 8));
    unsigned ready[256] = {0}, time = 0, loads = 0;
    for (unsigned i = 0; i < a.n; i++) {
        uint32_t* w = a.w[i];
        unsigned op = nv_get_field(w, 0, 16), dst = nv_get_field(w, 16, 24);
        if (op == 0x7625) ready[dst + 1] = time + 13;
        if (op == 0x7a10) CK(time >= ready[dst]);
        if (op == 0x7981) {
            unsigned addr = nv_get_field(w, 24, 32);
            CK(nv_get_field(w, 113, 116) == 0);
            if (!mode) {
                static const unsigned barriers[] = {2, 3, 1, 1, 4, 4, 4, 4, 1, 1};
                CK(loads < 10 && addr == (loads < 8 ? 8 : 6));
                CK(nv_get_field(w, 110, 113) == barriers[loads]);
            }
            loads++;
        }
        if (!mode && op == 0x7984) CK(nv_get_field(w, 110, 113) == 5);
        if (!mode && op == 0x7812 && (dst == 52 || dst == 54))
            CK(nv_get_field(w, 116, 122) == (dst == 52 ? 4 : 8));
        time += nv_get_field(w, 105, 109);
    }
    CK(loads == 10);
}

static void test_fragment_prefetch(unsigned mode, unsigned pattern) {
    nir_shader* s = new_shader();
    s->info.workgroup_size[0] = 32;
    s->info.workgroup_size[1] = 1;
    s->info.shared_size = 4096;
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* one = nir_imm_int(&b, 1);
    nir_def* off = nir_imul_imm(&b, tid, 8);
    nir_def* stride = pattern ? nir_load_uniform(&b, 1, 32, zero, .base = 0, .range = 4) : NULL;
    nir_loop* loop = nir_push_loop(&b);
    nir_phi_instr* iv = nir_phi_instr_create(s);
    nir_def_init(&iv->instr, &iv->def, 1, 32);
    nir_builder_instr_insert(&b, &iv->instr);
    nir_def* base = nir_iadd(&b, off, nir_imul_imm(&b, &iv->def, 4096));
    nir_def* acc = tid;
    for (unsigned tile = 0; tile < 2; tile++) {
        nir_def* data[12];
        nir_def* row = nir_iadd_imm(&b, base, 2048 * tile);
        if (tile && mode == 3) row = nir_iadd(&b, row, nir_iand_imm(&b, acc, 248));
        if (tile && mode == 4) store_counter(&b, off, acc);
        for (unsigned i = 0; i < 6; i++) {
            bool last = tile && i == 5;
            nir_def* v =
                nir_load_ssbo(&b, 2, 32, last && mode == 2 ? zero : one, nir_iadd_imm(&b, row, 256 * i),
                              .align_mul = 8,
                              .access = last && mode == 1 ? ACCESS_VOLATILE
                                                          : ACCESS_CAN_REORDER | ACCESS_NON_WRITEABLE);
            data[2 * i] = nir_channel(&b, v, 0);
            data[2 * i + 1] = nir_channel(&b, v, 1);
        }
        for (unsigned i = 0; i < 4; i++) {
            unsigned j = 4 * tile + i;
            nir_def* addr = off;
            if (pattern) {
                unsigned mismatch = j == 7 ? pattern : 0;
                nir_def* idx = mismatch == 2 ? tid : &iv->def;
                if (j) idx = nir_iadd(&b, nir_imm_int(&b, mismatch == 3 ? 9 : j), idx);
                nir_def* pos = nir_imul(&b, idx, mismatch == 4 ? tid : stride);
                nir_def* delta = nir_imul_imm(&b, pos, mismatch == 5 ? 16 : 8);
                addr = nir_iand_imm(&b, nir_iadd(&b, mismatch == 6 ? tid : off, delta),
                                    mismatch == 7 ? -16 : -8);
            }
            nir_def* v = nir_load_shared(&b, 2, 32, addr, .base = pattern ? 0 : 256 * j, .align_mul = 8);
            nir_intrinsic_instr* dot = nir_intrinsic_instr_create(s, nir_intrinsic_imma8);
            nir_def* args[] = {acc,
                               data[3 * i],
                               data[3 * i + 1],
                               data[3 * i + 2],
                               nir_channel(&b, v, 0),
                               nir_channel(&b, v, 1),
                               zero,
                               one};
            for (unsigned j = 0; j < 8; j++) dot->src[j] = nir_src_for_ssa(args[j]);
            nir_def_init(&dot->instr, &dot->def, 4, 32);
            nir_builder_instr_insert(&b, &dot->instr);
            acc = nir_channel(&b, &dot->def, 0);
        }
    }
    nir_intrinsic_instr* dot = nir_intrinsic_instr_create(s, nir_intrinsic_imma8);
    nir_def* args[] = {acc, tid, tid, tid, tid, tid, zero, zero};
    for (unsigned j = 0; j < 8; j++) dot->src[j] = nir_src_for_ssa(args[j]);
    nir_def_init(&dot->instr, &dot->def, 4, 32);
    nir_builder_instr_insert(&b, &dot->instr);
    store_counter(&b, off, nir_channel(&b, &dot->def, 0));
    nir_def* next = nir_iadd_imm(&b, &iv->def, 1);
    nir_if* done = nir_push_if(&b, nir_ige(&b, next, nir_iadd_imm(&b, tid, 1)));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, done);
    nir_pop_loop(&b, loop);
    nir_phi_instr_add_src(iv, nir_loop_predecessor_block(loop), zero);
    nir_phi_instr_add_src(iv, nir_loop_last_block(loop), next);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned dots = 0, loads = 0, deferred = 0, masks = 0, shared = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        unsigned op = be.bin[i] & 511;
        if (op == 0x037) dots++;
        if (op == 0x184) shared++;
        if ((be.bin[i] & 0xffff) == 0x7812 &&
            (be.bin[i + 1] == 0xfffffff8u || be.bin[i + 1] == 0xfffffff0u)) masks++;
        if (op != 0x181) continue;
        unsigned wr = (be.bin[i + 3] >> 14) & 7;
        CK(dots == (loads < 6 ? 0 : mode ? 4 : 2));
        CK(wr >= 1 && wr <= 5 && ((be.bin[i + 3] >> 17) & 7) == 0);
        CK(((be.bin[i + 2] >> 9) & 7) == 5);
        unsigned dst = (be.bin[i] >> 16) & 255;
        unsigned j = i + 4;
        for (; j < be.bin_words && !(be.bin[j + 3] & (1u << (20 + wr))); j += 4) {
            if ((be.bin[j] & 511) != 0x037) continue;
            unsigned a = be.bin[j] >> 24;
            CK(dst + 1 < a || dst >= a + 4);
            unsigned breg = be.bin[j + 1] & 255;
            CK(dst + 1 < breg || dst >= breg + 2);
            unsigned out = (be.bin[j] >> 16) & 255;
            CK(dst + 1 < out || dst >= out + 4);
            if (dots == 2) deferred++;
        }
        CK(j < be.bin_words);
        loads++;
    }
    CK(dots == 9 && loads == 12);
    CK(mode || deferred > 0);
    CK(shared == 8);
    if (pattern) CK(masks == (pattern == 1 ? 1 : 8));
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_guarded_dots(unsigned mode, unsigned width) {
    nir_shader* s = new_shader();
    nir_function_impl* impl = nir_function_impl_create(nir_function_create(s, "main"));
    nir_builder b = nir_builder_create(impl);
    b.cursor = nir_before_block(nir_start_block(impl));
    nir_def* tid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
    nir_def* zero = nir_imm_int(&b, 0);
    nir_def* hd = nir_load_uniform(&b, 1, 32, zero, .base = 0, .range = 4);
    nir_def* test = mode == 3 ? nir_load_uniform(&b, 1, 32, zero, .base = 4, .range = 4) : hd;
    nir_def* aligned = nir_ieq_imm(&b, nir_iand_imm(&b, test, mode == 1 ? 1 : 3), 0);
    nir_def* small = nir_ilt_imm(&b, hd, 129);
    nir_def* fast = mode == 4 ? nir_ior(&b, aligned, small) : nir_iand(&b, aligned, small);
    nir_def* flag = nir_b2i32(&b, fast);
    nir_def* fallback = width == 2 ? nir_ieq_imm(&b, flag, 0) : nir_inot(&b, nir_ine_imm(&b, flag, 0));
    nir_if* guard = nir_push_if(&b, fallback);
    if (mode != 2) nir_push_else(&b, guard);
    nir_def* off = nir_imul_imm(&b, nir_imul(&b, hd, tid), 4);
    nir_def* q[4][4];
    for (unsigned i = 0; i < width; i++)
        for (unsigned j = 0; j < 4; j++)
            q[i][j] = nir_i2f32(&b, nir_iadd_imm(&b, tid, 4*i + j + 1));
    nir_loop* loop = nir_push_loop(&b);
    nir_def* a = nir_b2i32(&b, nir_ilt_imm(&b, tid, 5));
    nir_def* c = nir_b2i32(&b, nir_ige_imm(&b, tid, 1));
    nir_if* branch = nir_push_if(&b, nir_iand(&b, nir_ine_imm(&b, a, 0), nir_ine_imm(&b, c, 0)));
    nir_def* v[8];
    for (unsigned i = 0; i < 8; i++) {
        nir_def* addr = nir_iadd_imm(&b, off, 4 * (i % 4));
        v[i] = nir_load_ssbo(&b, 1, 32, nir_imm_int(&b, 1 + i / 4), addr,
            .align_mul = 4, .access = ACCESS_NON_WRITEABLE |
                (mode == 5 ? ACCESS_VOLATILE : ACCESS_CAN_REORDER));
    }
    nir_push_else(&b, branch);
    nir_pop_if(&b, branch);
    for (unsigned i = 0; i < 8; i++) v[i] = nir_if_phi(&b, v[i], zero);
    nir_def* dot[4];
    for (unsigned i = 0; i < width; i++) {
        dot[i] = nir_fmul(&b, v[0], q[i][0]);
        for (unsigned j = 1; j < 4; j++) dot[i] = nir_ffma(&b, v[j], q[i][j], dot[i]);
    }
    for (unsigned i = 0; i < width; i++) store_counter(&b, nir_iadd_imm(&b, off, 4*i), dot[i]);
    for (unsigned i = 4; i < 8; i++) store_counter(&b, nir_iadd_imm(&b, off, 4*i), v[i]);
    nir_if* stop = nir_push_if(&b, nir_ine_imm(&b, v[7], 0));
    nir_jump(&b, nir_jump_break);
    nir_pop_if(&b, stop);
    nir_pop_loop(&b, loop);
    nir_pop_if(&b, guard);
    struct nv_be_result be;
    char err[1024] = {0};
    CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
    unsigned loads = 0, first = 0;
    for (unsigned i = 0; i < be.bin_words; i += 4) {
        if ((be.bin[i] & 0x1ff) != 0x181) continue;
        CK(((be.bin[i+2] >> 9) & 7) == (mode ? 4 : 6));
        if (!loads++) first = i;
    }
    CK(loads == (mode ? 8 : 2));
    if (!mode) {
        CK(first + 4 * (11 + 4 * width) <= be.bin_words);
        CK((be.bin[first+4] & 0xffff) == 0x7625);
        CK((be.bin[first+8] & 0x1ff) == 0x181);
        CK(((be.bin[first+4] >> 16) & 255) == (be.bin[first+8] >> 24));
        for (unsigned i = first + 4; i <= first + 8; i += 4) CK(!(be.bin[i+3] >> 20 & 32));
        CK(be.bin[first+15] >> 20 & 32);
        unsigned raw[256] = {0}, waw[256] = {0}, time = 0;
        for (unsigned i = 0; i < 8 + 4 * width; i++) {
            const uint32_t* w = be.bin + first + 12 + 4 * i;
            unsigned op = w[0] & 0xffff, dst = w[0] >> 16 & 255;
            CK(op == (i < 8 ? 0x7207 : i < 8 + width ? 0x7220 : 0x7223));
            CK(time >= waw[dst] && time >= raw[w[0] >> 24] && time >= raw[w[1] & 255]);
            if (op == 0x7223) CK(time >= raw[w[2] & 255]);
            raw[dst] = time + (op == 0x7207 ? 6 : 4);
            waw[dst] = time + 6;
            unsigned delay = w[3] >> 9 & 15;
            CK(delay && (i + 1 < 8 + 4 * width || delay == 6));
            time += delay;
        }
        CK(time <= 36);
    }
    nv_be_result_free(&be);
    ralloc_free(s);
}

static void test_predicate_window(void) {
    enum { RZ_ADDR, WAITED, LIVE_ADDR, BUSY_P2, LIVE_MASK, LABEL, WAIT, WRITE, INVERT };
    nv_asm* a = malloc(sizeof(*a));
    CK(a);
    for (unsigned mode = RZ_ADDR; mode <= INVERT; mode++) {
        nv_asm_init(a);
        nv_ctrl alu = nv_ctrl_none(), cmp = alu, load = alu;
        alu.delay = load.delay = 6;
        cmp.delay = 13;
        load.wr_bar = 5;
        load.rd_bar = 0;
        uint32_t w[4];
        int done = nv_asm_label(a);
        nv_asm_bssy(a, 1, done, nv_pt(), alu);
        nv_lds(w, 13, mode == WAITED || mode == LIVE_ADDR ? nv_gpr(11) : nv_zero(), 0, NV_MT_B32, load);
        nv_asm_emit(a, w);
        nv_ctrl use = alu;
        use.wt_mask = mode == WAITED ? 33 : mode == WRITE ? 0 : 32;
        nv_mov(w, 15, nv_gpr(13), use);
        nv_asm_emit(a, w);
        unsigned first = a->n;
        for (unsigned t = 0; t < 2; t++) {
            nv_fsetp(w, 0, nv_gpr(15), nv_imm(t ? 0x00800000 : 0x7e800000),
                     t ? NV_FCMP_OLT : NV_FCMP_OGT, NV_SET_AND, nv_pt(), 0, cmp);
            nv_asm_emit(a, w);
            nv_sel(w, 17 + t, nv_zero(), nv_imm(0xffffffff), mode == INVERT ? nv_p(0) : nv_pn(0), alu);
            nv_asm_emit(a, w);
        }
        if (mode == LABEL) nv_asm_bind(a, nv_asm_label(a));
        nv_fmul(w, 19, nv_gpr(13), nv_imm(0x3e800000), 0, 0, NV_RND_NEAREST, alu);
        if (mode == WAIT) nv_set_field(w, 116, 122, 4);
        nv_asm_emit(a, w);
        for (unsigned t = 0; t < 4; t++) {
            if (t) {
                nv_isetp(w, 0, nv_gpr(t == 2 ? 18 : 17), nv_zero(), NV_ICMP_NE, NV_SET_AND,
                         nv_pt(), 0, 0, cmp);
                nv_asm_emit(a, w);
            }
            nv_sel(w, 20 + t, nv_gpr(19), nv_gpr(13), nv_p(0), alu);
            nv_asm_emit(a, w);
        }
        nv_asm_bra(a, done, nv_pt(), alu);
        nv_asm_bind(a, done);
        nv_mov(w, 24, nv_gpr(mode == LIVE_MASK ? 17 : 20), alu);
        if (mode == BUSY_P2) nv_set_guard(w, nv_p(2));
        nv_asm_emit(a, w);
        CK(!nv_asm_finish(a));
        uint32_t original[20][4];
        unsigned n = a->n;
        CK(n <= 20);
        memcpy(original, a->w, n * sizeof w);
        CK(!nv_compact_masks(a));
        if (mode != RZ_ADDR && mode != WAITED) {
            CK(a->n == n && !memcmp(original, a->w, n * sizeof w));
            continue;
        }
        CK(a->n == n - 5 && a->patch[1].instr == a->n - 2);
        CK(a->label_at[done] == 4 * (int)(a->n - 1));
        CK(nv_get_field(a->w[0], 34, 64) == 4 * (a->n - 2));
        CK(nv_get_field(a->w[first + 1], 81, 84) == 2);
        unsigned cycle = 0;
        for (unsigned t = 0; t < 7; t++) {
            const uint32_t* ins = a->w[first + t];
            if (t == 1) CK(cycle == 6);
            if (t >= 3) CK(cycle >= 19 && nv_get_field(ins, 87, 90) == (t & 1 ? 2 : 0));
            cycle += nv_get_field(ins, 105, 109);
        }
    }
    free(a);
}

int main(void) {
    for (unsigned mode = 0; mode < 4; mode++)
        test_shared_load_pipeline(mode);
    test_predicate_window();
    for (unsigned mode = 0; mode < 27; mode++) test_quant_prefetch(mode);
    for (unsigned mode = 0; mode < 8; mode++) test_u8_weights(mode);
    for (unsigned mode = 0; mode < 6; mode++) test_byte_stripes(mode);
    for (unsigned mode = 0; mode < 5; mode++) test_weight_order(mode);
    test_guarded_dots(0, 2);
    for (unsigned mode = 0; mode < 6; mode++) test_guarded_dots(mode, 4);
    test_mixed_address_cache(0, 40, false);
    test_mixed_address_cache(4, 40, true);
    test_mixed_address_cache(5, 48, false);
    for (unsigned mode = 0; mode < 8; mode++) test_lex_select(mode & 1, mode & 2, mode & 4);
    for (unsigned mode = 0; mode < 7; mode++) test_byte_loop(mode);
    for (unsigned mode = 0; mode < 5; mode++) test_fragment_prefetch(mode, 0);
    for (unsigned pattern = 1; pattern <= 7; pattern++) test_fragment_prefetch(0, pattern);
    test_mixed_fragments(false, 1);
    test_mixed_fragments(true, 1);
    test_mixed_fragments(false, 2);
    unsigned merged = test_loop_update(0);
    for (unsigned mode = 1; mode < 5; mode++) CK(test_loop_update(mode) > merged);
    test_last_block_write();
    test_tanh_saturation();
    test_f2i_uses();
    test_mask_pack(0x0f0f0f0fu, 0xf0f0f0f0u, false, false);
    test_mask_pack(0x97531afcu, 0x68ace503u, false, true);
    test_mask_pack(0x0f0f0f0fu, 0xf0f0f0f1u, false, false);
    test_mask_pack(0x0f0f0f0fu, 0xf0f0f0f0u, true, true);
    test_imma_fragments(false, false, false, false);
    test_imma_fragments(true, false, false, false);
    test_imma_fragments(false, true, false, false);
    test_imma_fragments(false, false, true, false);
    test_imma_fragments(false, false, false, true);
    test_load_groups(false, -1);
    test_load_groups(true, -1);
    test_load_groups(false, 2);
    test_load_groups(false, 7);
    test_imma8_load(false, false, false);
    test_imma8_load(true, false, false);
    test_imma8_load(false, true, false);
    test_imma8_load(false, false, true);
    test_reduction_shuffles(1);
    test_reduction_shuffles(2);
    test_reduction_shuffles(4);
    test_ssbo_dispatch(2, 1, false, false);
    test_ssbo_dispatch(4, 1, false, false);
    test_ssbo_dispatch(2, 3, false, false);
    test_ssbo_dispatch(2, 1, true, false);
    test_ssbo_dispatch(2, 3, false, true);
    test_ssbo_dispatch(4, 3, false, true);
    /* if_else_phi: r = (tid.x < 4) ? 10 : 20; store_shared(r) */
    {
        nir_shader* s = new_shader();
        nir_function* fn = nir_function_create(s, "main");
        nir_function_impl* impl = nir_function_impl_create(fn);
        nir_builder b = nir_builder_create(impl);
        b.cursor = nir_before_block(nir_start_block(impl));
        nir_def* x = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
        nir_if* nif = nir_push_if(&b, nir_ilt(&b, x, nir_imm_int(&b, 4)));
        nir_def* a = nir_imm_int(&b, 10);
        nir_push_else(&b, nif);
        nir_def* e = nir_imm_int(&b, 20);
        nir_pop_if(&b, nif);
        nir_def* r = nir_if_phi(&b, a, e);
        nir_store_shared(&b, r, nir_imm_int(&b, 0), .base = 0);
        struct nv_be_result be;
        char err[1024] = {0};
        CK(nv_be_compile_compute(s, &be, 1, err, sizeof(err)));
        unsigned selects = 0;
        for (unsigned i = 0; i < be.bin_words; i += 4) {
            const uint32_t* w = be.bin + i;
            if ((w[0] & 0xfff) == 0x807 && w[1] == 20) selects++;
            CK((w[0] & 0xfff) != 0x802 || w[1] != 20);
        }
        CK(selects == 1);
        check_cubin(&be, "if_else_phi", 0);
        nv_be_result_free(&be);
        ralloc_free(s);
    }
    /* early_return: if (tid.x >= 4) return; store_shared(f2i(i2f(x)+1)) */
    {
        nir_shader* s = new_shader();
        nir_function* fn = nir_function_create(s, "main");
        nir_function_impl* impl = nir_function_impl_create(fn);
        nir_builder b = nir_builder_create(impl);
        b.cursor = nir_before_block(nir_start_block(impl));
        nir_def* x = nir_channel(&b, nir_load_local_invocation_id(&b), 0);
        nir_if* nif = nir_push_if(&b, nir_ige(&b, x, nir_imm_int(&b, 4)));
        nir_jump(&b, nir_jump_return);
        nir_pop_if(&b, nif);
        nir_def* f = nir_fadd(&b, nir_i2f32(&b, x), nir_imm_float(&b, 1.0f));
        nir_store_shared(&b, nir_f2i32(&b, f), nir_imm_int(&b, 0), .base = 0);
        /* A lone return lowers to a predicated EXIT, so no scope is opened. */
        compile(s, "early_return", 0);
    }
    /* loop_break: loop { x = load_shared(0); if (x >= 4) break;
     *               store_shared(x + 1, 0) }  (counter in shared, no SSA phi) */
    {
        nir_shader* s = new_shader();
        nir_function* fn = nir_function_create(s, "main");
        nir_function_impl* impl = nir_function_impl_create(fn);
        nir_builder b = nir_builder_create(impl);
        b.cursor = nir_before_block(nir_start_block(impl));
        nir_loop* loop = nir_push_loop(&b);
        nir_def* x = nir_load_shared(&b, 1, 32, nir_imm_int(&b, 0), .base = 0);
        nir_if* nif = nir_push_if(&b, nir_ige(&b, x, nir_imm_int(&b, 4)));
        nir_jump(&b, nir_jump_break);
        nir_pop_if(&b, nif);
        nir_store_shared(&b, nir_iadd(&b, x, nir_imm_int(&b, 1)),
                         nir_imm_int(&b, 0), .base = 0);
        nir_pop_loop(&b, loop);
        compile(s, "loop_break", 0);
    }
    const unsigned sizes[] = {1, 17, 32, 64, 256};
    for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        test_incoming_phi(sizes[i]);
        test_loop_resume(sizes[i]);
        test_pure_alu_loop(sizes[i]);
    }
    printf("control-flow compile and reconvergence OK (3 kernels, 10 loop launches)\n");
    return 0;
}