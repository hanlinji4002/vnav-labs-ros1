// Minimal SSE -> NEON mapping for LDSO on arm64 (only the six intrinsics LDSO uses).
#pragma once
#if defined(__aarch64__)
#include <arm_neon.h>
typedef float32x4_t __m128;
static inline __m128 _mm_load_ps(const float *p) { return vld1q_f32(p); }
static inline void _mm_store_ps(float *p, __m128 a) { vst1q_f32(p, a); }
static inline __m128 _mm_set1_ps(float w) { return vdupq_n_f32(w); }
static inline __m128 _mm_add_ps(__m128 a, __m128 b) { return vaddq_f32(a, b); }
static inline __m128 _mm_sub_ps(__m128 a, __m128 b) { return vsubq_f32(a, b); }
static inline __m128 _mm_mul_ps(__m128 a, __m128 b) { return vmulq_f32(a, b); }
#endif
