#include <adreno/adreno_prog.h>
#include "pglcompiler.h"
#include "q8b_kuda_image.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct kernel_spec {
    const char *name;
    uint8_t sizes[Q8B_KUDA_MAX_PARAMS];
    uint8_t nparams;
    uint8_t pointers[Q8B_KUDA_MAX_SSBO];
    uint8_t pointer_count;
    uint8_t row_params[3];
    uint8_t row_param_count;
};

static const struct kernel_spec specs[] = {
    { "vec_add", { 8, 8, 8, 4 }, 4, { 0, 1, 2 }, 3 },
    { "rmsnorm", { 8, 8, 8, 4, 4, 4 }, 6, { 0, 1, 2 }, 3 },
    { "gemv", { 8, 8, 8, 8, 4, 4 }, 6, { 0, 1, 2, 3 }, 4 },
    { "vec_mul", { 8, 8, 8, 4 }, 4, { 0, 1, 2 }, 3 },
    { "scale_f32", { 8, 8, 4 }, 3, { 0, 1 }, 2 },
    { "silu", { 8, 4 }, 2, { 0 }, 1 },
    { "gelu", { 8, 4 }, 2, { 0 }, 1 },
    { "rope_neox", { 8, 4, 4, 4, 4, 4 }, 6, { 0 }, 1 },
    { "rope_scaled", { 8, 4, 4, 4, 4, 4, 8 }, 7, { 0, 6 }, 2 },
    { "rope_neox_scaled", { 8, 4, 4, 4, 4, 4, 8 }, 7, { 0, 6 }, 2 },
    { "q4k_gemv", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q4k_gemvr8s1", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q6k_gemv", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    /* two x columns against one weight read: x holds 2*K floats, y 2*N */
    { "q4k_gemv2", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q6k_gemv2", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q4k_row", { 8, 8, 4, 4 }, 4, { 0, 1 }, 2 },
    { "q5k_row", { 8, 8, 4, 4 }, 4, { 0, 1 }, 2 },
    { "q6k_row", { 8, 8, 4, 4 }, 4, { 0, 1 }, 2 },
    { "attention_decode_gqa", { 8, 8, 8, 8, 4, 4, 4, 4, 4, 4 }, 10,
      { 0, 1, 2, 3 }, 4 },
    { "attention_decode_gqa_sc", { 8, 8, 8, 8, 4, 4, 4, 4, 4, 4, 4 }, 11,
      { 0, 1, 2, 3 }, 4 },
    { "add_rmsnorm", { 8, 8, 8, 8, 8, 4, 4 }, 7, { 0, 1, 2, 3, 4 }, 5 },
    { "silu_mul", { 8, 8, 8, 4 }, 4, { 0, 1, 2 }, 3 },
    { "gelu_mul", { 8, 8, 8, 4 }, 4, { 0, 1, 2 }, 3 },
    { "gelu_mul_rows", { 8, 8, 8, 4, 4, 4 }, 6, { 0, 1, 2 }, 3 },
    { "rms_add", { 8, 8, 8, 8, 4, 4, 4 }, 7, { 0, 1, 2, 3 }, 4 },
    { "rms_add_scale", { 8, 8, 8, 8, 8, 4, 4, 4 }, 8, { 0, 1, 2, 3, 4 }, 5 },
    { "rms_add_scale_norm", { 8, 8, 8, 8, 8, 8, 8, 4, 4, 4 }, 10,
      { 0, 1, 2, 3, 4, 5, 6 }, 7 },
    { "rope_qk", { 8, 4, 4, 8, 4, 4, 4, 4, 4, 8, 4 }, 11, { 0, 3, 9 }, 3 },
    { "argmax_f32", { 8, 4, 8 }, 3, { 0, 2 }, 2 },
    { "q4k_gemv3", { 8, 8, 4, 8, 8, 4, 8, 8, 4, 8, 4 }, 11,
      { 0, 1, 3, 4, 6, 7, 9 }, 7, { 2, 5, 8 }, 3 },
    { "q6k_gemv3", { 8, 8, 4, 8, 8, 4, 8, 8, 4, 8, 4 }, 11,
      { 0, 1, 3, 4, 6, 7, 9 }, 7, { 2, 5, 8 }, 3 },
    /* gemv3 with two x columns: x holds 2*K floats, each y 2*N */
    { "q4k_gemv3x2", { 8, 8, 4, 8, 8, 4, 8, 8, 4, 8, 4 }, 11,
      { 0, 1, 3, 4, 6, 7, 9 }, 7, { 2, 5, 8 }, 3 },
    /* three x columns against one weight read: x holds 3*K floats, y 3*N */
    { "q4k_gemvc3", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q4k_gemvc3s1", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    { "q6k_gemvc3", { 8, 8, 8, 4, 4 }, 5, { 0, 1, 2 }, 3, { 3 }, 1 },
    /* one row per workgroup */
    { "add_rmsnorm_rows", { 8, 8, 8, 8, 8, 4, 4 }, 7, { 0, 1, 2, 3, 4 }, 5 },
    { "attention_decode_gqa_rows", { 8, 8, 8, 8, 4, 4, 4, 4, 4, 4 }, 10,
      { 0, 1, 2, 3 }, 4 },
    { "attention_decode_gqa4_rows", { 8, 8, 8, 8, 4, 4, 4, 4, 4, 4, 4 }, 11,
      { 0, 1, 2, 3 }, 4 },
    /* qwen35 / qwen4exp gated delta net and output gate */
    { "sigmoid_mul", { 8, 8, 8, 4 }, 4, { 0, 1, 2 }, 3 },
    { "rope_neox_part", { 8, 4, 4, 4, 4, 4, 4 }, 7, { 0 }, 1 },
    { "ssm_conv_silu", { 8, 8, 8, 8, 8, 4, 4, 4 }, 8, { 0, 1, 2, 3, 4 }, 5 },
    { "gdn_step", { 8, 8, 8, 8, 8, 8, 8, 8, 4, 4, 4, 4, 4 }, 13,
      { 0, 1, 2, 3, 4, 5, 6, 7 }, 8 },
};

static char *read_source(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        perror(path);
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    rewind(f);
    if (size <= 0 || size > 1024 * 1024) {
        fclose(f);
        return NULL;
    }
    char *source = calloc((size_t)size + 1, 1);
    if (!source || fread(source, 1, (size_t)size, f) != (size_t)size) {
        free(source);
        fclose(f);
        return NULL;
    }
    fclose(f);
    return source;
}

static int align_records(FILE *out, uint32_t *offset)
{
    uint32_t aligned = (*offset + 7u) & ~7u;
    while (*offset < aligned) {
        if (fputc(0, out) == EOF)
            return 0;
        (*offset)++;
    }
    return 1;
}

static int build_one(FILE *out, const char *shader_dir,
                     const struct kernel_spec *spec,
                     struct q8b_kuda_record *rec, uint32_t *offset)
{
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s.comp", shader_dir, spec->name);
    char *source = read_source(path);
    if (!source)
        return 0;
    struct pglc_program program = {0};
    if (!pglc_compile_compute_raw(source, &program)) {
        fprintf(stderr, "%s: %s\n", path, program.log);
        free(source);
        pglc_program_free(&program);
        return 0;
    }
    /* "// q8b_rows_per_group <n>" in the shader: rows one workgroup covers */
    const char *rpg_tag = strstr(source, "q8b_rows_per_group ");
    unsigned rows_per_group = rpg_tag ?
        (unsigned)strtoul(rpg_tag + strlen("q8b_rows_per_group "), NULL, 10) : 0;
    free(source);
    const struct pglc_stage *stage = &program.stage[PGLC_STAGE_COMPUTE];
    uint32_t blob_bytes = pglc_program_serialize(&program, NULL, NULL, NULL, 0);
    uint8_t *blob = blob_bytes ? malloc(blob_bytes) : NULL;
    if (!blob || pglc_program_serialize(&program, NULL, NULL, blob,
                                       blob_bytes) != blob_bytes) {
        fprintf(stderr, "%s: serialization failed\n", path);
        free(blob);
        pglc_program_free(&program);
        return 0;
    }
    const adreno_prog_blob_t *header = (const void *)blob;
    const adreno_prog_kernel_t *ak = &header->kern[0];
    int ok = header->magic == ADRENO_PROG_MAGIC &&
             header->version == ADRENO_PROG_VERSION &&
             blob_bytes == sizeof(*header) + header->payload_bytes &&
             ak->num_ssbo == spec->pointer_count && ak->num_samp == 0 &&
             stage->local_size[0] && stage->local_size[1] && stage->local_size[2];
    memset(rec, 0, sizeof(*rec));
    strncpy(rec->name, spec->name, sizeof(rec->name) - 1);
    rec->nparams = spec->nparams;
    rec->param_base = 0x160;
    rec->pointer_count = spec->pointer_count;
    rec->uniform_dwords = stage->uniform_blob_dwords;
    unsigned param_offset = 0;
    for (unsigned p = 0; p < spec->nparams; p++) {
        unsigned size = spec->sizes[p];
        param_offset = (param_offset + size - 1) & ~(size - 1);
        rec->params[p].ordinal = p;
        rec->params[p].offset = param_offset;
        rec->params[p].size = size;
        param_offset += size;
        if (size == 4) {
            char name[16];
            snprintf(name, sizeof(name), "p%u", p);
            int found = 0;
            for (unsigned u = 0; u < stage->num_uniform_bindings; u++) {
                const struct pglc_uniform_binding *binding = &stage->uniform_bindings[u];
                if (!strcmp(name, binding->name)) {
                    if (binding->num_components != 1)
                        ok = 0;
                    rec->scalars[rec->scalar_count].ordinal = p;
                    rec->scalars[rec->scalar_count].uniform_dword = binding->dword_offset;
                    rec->scalar_count++;
                    found = 1;
                }
            }
            (void)found;
        }
    }
    rec->param_total = (param_offset + 3u) & ~3u;
    for (unsigned p = 0; p < spec->pointer_count; p++)
        rec->pointer_ordinals[p] = spec->pointers[p];
    if (rows_per_group > 0xffffu || (rows_per_group && !spec->row_param_count))
        ok = 0;
    if (rows_per_group) {
        rec->rows_per_group = (uint16_t)rows_per_group;
        for (unsigned p = 0; p < spec->row_param_count; p++)
            rec->params[spec->row_params[p]].flags = Q8B_KUDA_PARAM_ROWS;
    }
    for (unsigned u = 0; u < stage->num_uniform_bindings; u++) {
        const struct pglc_uniform_binding *binding = &stage->uniform_bindings[u];
        if (!strcmp("q8b_null_mask", binding->name)) {
            if (binding->num_components != 1 || rec->null_mask_present)
                ok = 0;
            rec->null_mask_dword = (uint16_t)binding->dword_offset;
            rec->null_mask_present = 1;
        }
    }
    if (stage->num_uniform_bindings != rec->scalar_count + rec->null_mask_present)
        ok = 0;
    memcpy(rec->local_size, stage->local_size, sizeof(rec->local_size));
    rec->shared_size = ak->shared_size;
    rec->frame_size = ak->pvtmem_size;
    rec->reg_count = (uint32_t)ak->max_reg + 1u;
    rec->cbank0_size = rec->param_total + rec->uniform_dwords * 4u;
    if (!align_records(out, offset))
        ok = 0;
    rec->blob_offset = *offset;
    rec->blob_bytes = blob_bytes;
    if (ok && fwrite(blob, 1, blob_bytes, out) == blob_bytes) {
        *offset += blob_bytes;
        printf("%-24s %6u bytes, %u SSBO, %u uniforms, local %ux%ux%u",
               spec->name, blob_bytes, ak->num_ssbo, rec->uniform_dwords,
               rec->local_size[0], rec->local_size[1], rec->local_size[2]);
        if (rec->rows_per_group)
            printf(", %u rows/group", rec->rows_per_group);
        printf("\n");
    } else {
        fprintf(stderr, "%s: incompatible kernel reflection or output failure\n", path);
        ok = 0;
    }
    free(blob);
    pglc_program_free(&program);
    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 3) {
        fprintf(stderr, "usage: %s shader-dir output.q8b\n", argv[0]);
        return 1;
    }
    const uint32_t count = sizeof(specs) / sizeof(specs[0]);
    struct q8b_kuda_header header = {
        Q8B_KUDA_MAGIC, Q8B_KUDA_VERSION, sizeof(header), 0, count, { 0, 0, 0 }
    };
    struct q8b_kuda_record *records = calloc(count, sizeof(*records));
    if (!records)
        return 1;
    FILE *out = fopen(argv[2], "w+b");
    if (!out) {
        perror(argv[2]);
        free(records);
        return 1;
    }
    uint32_t offset = sizeof(header) + count * sizeof(*records);
    fwrite(&header, 1, sizeof(header), out);
    fwrite(records, sizeof(*records), count, out);
    pglc_set_version(690);
    int ok = 1;
    for (uint32_t i = 0; i < count; i++)
        ok &= build_one(out, argv[1], &specs[i], &records[i], &offset);
    header.total_bytes = offset;
    if (ok) {
        rewind(out);
        ok = fwrite(&header, 1, sizeof(header), out) == sizeof(header) &&
             fwrite(records, sizeof(*records), count, out) == count;
        ok &= fclose(out) == 0;
    } else {
        fclose(out);
    }
    free(records);
    if (!ok) {
        remove(argv[2]);
        return 1;
    }
    printf("%s: %u kernels, %u bytes\n", argv[2], count, offset);
    return 0;
}
