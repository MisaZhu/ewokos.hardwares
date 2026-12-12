/*
 * a100_math.c - A100 blob 自包含标量数学(double 中间精度,float 出口)。
 * 仅 rope 的 powf/cosf/sinf 用到;精度与 CUDA float 路径相当。
 */
#include <stdint.h>

static double bits2d(uint64_t u) { double d; __builtin_memcpy(&d, &u, 8); return d; }
static uint64_t d2bits(double d) { uint64_t u; __builtin_memcpy(&u, &d, 8); return u; }

static double ldexp_d(double x, int n) {
    /* 2^n 缩放,处理非规格化边界够用即可(rope/exp 值域温和)。 */
    if(n > 1023) n = 1023;
    if(n < -1022) n = -1022;
    uint64_t scale = (uint64_t)(n + 1023) << 52;
    return x * bits2d(scale);
}

static double exp_d(double x) {
    if(x != x) return x;
    if(x > 709.0) return bits2d(0x7ff0000000000000ULL);
    if(x < -745.0) return 0.0;
    double n = __builtin_round(x * 1.4426950408889634);
    double r = x - n * 0.6931471805599453;
    /* exp(r) 泰勒级数,|r|<=ln2/2,12 项到 double 精度 */
    double term = 1.0, sum = 1.0;
    for(int i = 1; i <= 12; i++) {
        term *= r / i;
        sum += term;
    }
    return ldexp_d(sum, (int)n);
}

static double log_d(double x) {
    if(x <= 0.0) return x == 0.0 ? -bits2d(0x7ff0000000000000ULL) : bits2d(0x7ff8000000000000ULL);
    /* 手动 frexp:x = m * 2^e, m in [0.5,1)(输入均为规格化正数)。
       e = 偏置指数-1022,m 取 0.5×1.mantissa,故 log(x)=log(m)+e*ln2。 */
    uint64_t u = d2bits(x);
    int e = (int)((u >> 52) & 0x7ff) - 1022;
    double m = bits2d((u & 0x800fffffffffffffULL) | 0x3fe0000000000000ULL);
    /* log(m) = 2*atanh((m-1)/(m+1)),级数收敛快 */
    double t = (m - 1.0) / (m + 1.0);
    double t2 = t * t;
    double sum = 0.0, term = t;
    for(int i = 0; i < 24; i++) {
        sum += term / (2 * i + 1);
        term *= t2;
    }
    return 2.0 * sum + e * 0.6931471805599453;
}

static double sin_d(double x) {
    /* 归约到 [-pi/4, pi/4] */
    double q = __builtin_round(x * 0.6366197723675814);  /* 2/pi */
    int quadrant = (int)q & 3;
    double r = x - q * 1.5707963267948966;
    double r2 = r * r;
    /* sin(r) 泰勒,|r|<=pi/4 */
    double s = r * (1.0 - r2 / 6.0 * (1.0 - r2 / 20.0 * (1.0 - r2 / 42.0 * (1.0 - r2 / 72.0))));
    double c = 1.0 - r2 / 2.0 * (1.0 - r2 / 12.0 * (1.0 - r2 / 30.0 * (1.0 - r2 / 56.0)));
    switch(quadrant) {
    case 0: return s;
    case 1: return c;
    case 2: return -s;
    default: return -c;
    }
}

static double cos_d(double x) {
    return sin_d(x + 1.5707963267948966);
}

float expf(float x) { return (float)exp_d(x); }
float logf(float x) { return (float)log_d(x); }
float powf(float a, float b) {
    if(a == 1.0f || b == 0.0f) return 1.0f;
    if(a <= 0.0f) return a == 0.0f ? 0.0f : bits2d(0x7ff8000000000000ULL);
    return (float)exp_d((double)b * log_d(a));
}
float sinf(float x) { return (float)sin_d(x); }
float cosf(float x) { return (float)cos_d(x); }
float sqrtf(float x) { return __builtin_sqrtf(x); }
float fabsf(float x) { return __builtin_fabsf(x); }