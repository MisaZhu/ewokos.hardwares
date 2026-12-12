/* A100 blob 自包含数学声明(freestanding,无 libc)。 */
#ifndef K3_A100_MATH_H
#define K3_A100_MATH_H
float sinf(float x);
float cosf(float x);
float expf(float x);
float logf(float x);
float powf(float a, float b);
float sqrtf(float x);
float fabsf(float x);
#endif