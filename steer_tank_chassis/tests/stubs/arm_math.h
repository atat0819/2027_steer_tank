#ifndef TEST_ARM_MATH_H
#define TEST_ARM_MATH_H
#include <stdint.h>
#include <math.h>
#include <string.h>
#include <type_traits>
#ifndef PI
#define PI 3.14159265358979f
#endif
typedef float float32_t;
static inline float32_t arm_sin_f32(float32_t x) { return sinf(x); }
static inline float32_t arm_cos_f32(float32_t x) { return cosf(x); }
#endif
