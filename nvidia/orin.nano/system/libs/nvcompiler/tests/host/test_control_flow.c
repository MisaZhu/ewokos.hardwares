/* Host test: structured control flow through nv_be_compile_compute.
 * Three kernels exercise the branch/phi/return/loop machinery:
 *   if_else_phi  - if/else producing a value (phi resolved by pred-end moves)
 *   early_return - the shadertoy-wrapper bounds check (divergent return)
 *   loop_break   - a loop with a break (back edge + BSSY/BSYNC), no SSA phi
 * Each is compiled, wrapped into a cubin, parsed back, and written for the
 * nvdisasm round-trip. */
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "nv_backend.h"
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

int main(void) {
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
        compile(s, "if_else_phi", 0);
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
        test_loop_resume(sizes[i]);
        test_pure_alu_loop(sizes[i]);
    }
    printf("control-flow compile and reconvergence OK (3 kernels, 10 loop launches)\n");
    return 0;
}