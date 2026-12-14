/* blobmath - 验证 A100 blob 自实现数学(a100_math.c)精度,对比主机 openlibm。 */
#include <stdio.h>
float powf(float, float);
float sinf(float);
float cosf(float);
float expf(float);
float logf(float);

int main(void) {
    /* llama3 rope: theta=500000, cols=64(head_dim), f=pow(theta,-2j/64)/ff */
    printf("powf(500000,-0.03125)=%.9g\n", powf(500000.0f, -0.03125f));
    printf("powf(500000,-0.0625)=%.9g\n", powf(500000.0f, -0.0625f));
    printf("powf(500000,-0.09375)=%.9g\n", powf(500000.0f, -0.09375f));
    printf("powf(500000,-0.5)=%.9g\n", powf(500000.0f, -0.5f));
    printf("powf(500000,-0.96875)=%.9g\n", powf(500000.0f, -0.96875f));
    printf("powf(10000,-0.25)=%.9g\n", powf(10000.0f, -0.25f));
    /* angle = pos*f, pos up to ~6 */
    printf("sinf(0.5)=%.9g cosf(0.5)=%.9g\n", sinf(0.5f), cosf(0.5f));
    printf("sinf(3.0)=%.9g cosf(3.0)=%.9g\n", sinf(3.0f), cosf(3.0f));
    printf("sinf(6.28)=%.9g cosf(6.28)=%.9g\n", sinf(6.28f), cosf(6.28f));
    printf("sinf(0.001)=%.9g cosf(0.001)=%.9g\n", sinf(0.001f), cosf(0.001f));
    printf("expf(-5)=%.9g logf(500000)=%.9g\n", expf(-5.0f), logf(500000.0f));
    return 0;
}