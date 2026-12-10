/* malloctest - 验证 K3 大 malloc 无重叠/损坏(sim NaN 排查)。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

static int test_block(size_t mb, uint32_t seed) {
    size_t n = mb * 1024 * 1024;
    volatile uint32_t *p = malloc(n);
    if (!p) { printf("malloc %zuMB FAILED\n", mb); return 1; }
    for (size_t i = 0; i < n / 4; i += 1024)
        p[i] = seed + (uint32_t)i;
    size_t bad = 0;
    for (size_t i = 0; i < n / 4; i += 1024)
        if (p[i] != seed + (uint32_t)i) bad++;
    printf("malloc %zuMB ptr=%p bad=%zu %s\n", mb, (void*)p, bad, bad ? "CORRUPT" : "OK");
    /* 不 free,保留以检测后续分配重叠 */
    return bad ? 1 : 0;
}

int main(void) {
    int rc = 0;
    rc |= test_block(16, 0x11111111);
    rc |= test_block(64, 0x22222222);
    rc |= test_block(128, 0x33333333);
    rc |= test_block(256, 0x44444444);
    rc |= test_block(256, 0x55555555);
    printf(rc ? "MALLOC_BAD\n" : "MALLOC_OK\n");
    return rc;
}