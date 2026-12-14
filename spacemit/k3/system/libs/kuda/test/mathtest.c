/* mathtest - 验证板端 openlibm 数学函数精度(对比主机参考)。 */
#include <stdio.h>
#include <math.h>

int main(void) {
    printf("sqrtf(2)=%.9g\n", sqrtf(2.0f));
    printf("expf(1)=%.9g\n", expf(1.0f));
    printf("expf(-5)=%.9g\n", expf(-5.0f));
    printf("expf(20)=%.9g\n", expf(20.0f));
    printf("logf(2)=%.9g\n", logf(2.0f));
    printf("powf(500000,-0.5)=%.9g\n", powf(500000.0f, -0.5f));
    printf("powf(10000,-0.25)=%.9g\n", powf(10000.0f, -0.25f));
    printf("sinf(1)=%.9g\n", sinf(1.0f));
    printf("cosf(1)=%.9g\n", cosf(1.0f));
    printf("sinf(100)=%.9g\n", sinf(100.0f));
    printf("cosf(100)=%.9g\n", cosf(100.0f));
    printf("tanhf(0.5)=%.9g\n", tanhf(0.5f));
    return 0;
}