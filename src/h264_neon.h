/* SSE2 operations used by the shared H.264 pixel kernels, little-endian NEON.
 * Keep the same lane order, saturation and rounding on both hosts. */
#pragma once
#include <arm_neon.h>

typedef uint8x16_t __m128i;
#define _mm_setzero_si128() vdupq_n_u8(0)
#define _mm_set1_epi8(x) vdupq_n_u8(x)
#define _mm_set1_epi16(x) ((__m128i)vdupq_n_s16(x))
#define _mm_set1_epi32(x) ((__m128i)vdupq_n_s32(x))
#define _mm_cvtsi128_si32(x) vgetq_lane_s32((int32x4_t)(x), 0)
#define _mm_cvtsi32_si128(x) ((__m128i)vsetq_lane_s32((x), vdupq_n_s32(0), 0))
#define _mm_loadu_si128(p) vld1q_u8((const uint8_t *)(p))
#define _mm_loadl_epi64(p) vcombine_u8(vld1_u8((const uint8_t *)(p)), vdup_n_u8(0))
#define _mm_storeu_si128(p,x) vst1q_u8((uint8_t *)(p), (x))
#define _mm_storel_epi64(p,x) vst1_u8((uint8_t *)(p), vget_low_u8(x))
#define _mm_and_si128 vandq_u8
#define _mm_or_si128 vorrq_u8
#define _mm_max_epu8 vmaxq_u8
#define _mm_subs_epu8 vqsubq_u8
#define _mm_srli_si128(x,n) vextq_u8((x), vdupq_n_u8(0), (n))
#define _mm_srli_epi16(x,n) ((__m128i)vshrq_n_u16((uint16x8_t)(x), (n)))
#define _mm_srai_epi16(x,n) ((__m128i)vshrq_n_s16((int16x8_t)(x), (n)))
#define _mm_srli_epi32(x,n) ((__m128i)vshrq_n_u32((uint32x4_t)(x), (n)))
#define _mm_slli_epi32(x,n) ((__m128i)vshlq_n_u32((uint32x4_t)(x), (n)))
#define _mm_add_epi32(a,b) ((__m128i)vaddq_u32((uint32x4_t)(a), (uint32x4_t)(b)))
#define _mm_add_epi16(a,b) ((__m128i)vaddq_u16((uint16x8_t)(a), (uint16x8_t)(b)))
#define _mm_sub_epi16(a,b) ((__m128i)vsubq_u16((uint16x8_t)(a), (uint16x8_t)(b)))
#define _mm_mullo_epi16(a,b) ((__m128i)vmulq_u16((uint16x8_t)(a), (uint16x8_t)(b)))
#define _mm_unpacklo_epi8 vzip1q_u8
#define _mm_unpacklo_epi16(a,b) ((__m128i)vzip1q_u16((uint16x8_t)(a), (uint16x8_t)(b)))
#define _mm_unpackhi_epi16(a,b) ((__m128i)vzip2q_u16((uint16x8_t)(a), (uint16x8_t)(b)))
#define _mm_packs_epi32(a,b) ((__m128i)vcombine_s16(vqmovn_s32((int32x4_t)(a)), vqmovn_s32((int32x4_t)(b))))
#define _mm_packus_epi16(a,b) vcombine_u8(vqmovun_s16((int16x8_t)(a)), vqmovun_s16((int16x8_t)(b)))

static inline __m128i _mm_madd_epi16(__m128i a, __m128i b) {
    int16x8_t x = (int16x8_t)a, y = (int16x8_t)b;
    return (__m128i)vpaddq_s32(vmull_s16(vget_low_s16(x), vget_low_s16(y)), vmull_high_s16(x, y));
}
static inline __m128i _mm_sad_epu8(__m128i a, __m128i b) {
    return (__m128i)vpaddlq_u32(vpaddlq_u16(vpaddlq_u8(vabdq_u8(a, b))));
}
