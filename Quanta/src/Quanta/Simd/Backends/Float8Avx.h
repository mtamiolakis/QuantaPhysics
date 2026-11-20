#pragma once

// AVX2 backend for 8-lane registers. Only included from Float8.h.

namespace Quanta::Simd
{
	// 8 float lanes in one AVX register. Used vertically: one value of 8 different items.
	struct Float8
	{
		__m256 v;
	};

	// The result of a comparison: per lane all ones (true) or all zeros (false).
	// Opaque: only use it through And, Or, AndNot, Not, Select, MoveMask, Any, All.
	struct Mask8
	{
		__m256 v;
	};

	// The width is in the name: an overload can't differ by return type alone.
	inline Float8 Zero8() { return { _mm256_setzero_ps() }; }
	inline Float8 Splat8(const float value) { return { _mm256_set1_ps(value) }; }

	// 'data' must be 32-byte aligned.
	inline Float8 Load8(const float* data) { return { _mm256_load_ps(data) }; }
	inline Float8 LoadUnaligned8(const float* data) { return { _mm256_loadu_ps(data) }; }
	inline void Store(const Float8 a, float* data) { _mm256_store_ps(data, a.v); }
	inline void StoreUnaligned(const Float8 a, float* data) { _mm256_storeu_ps(data, a.v); }

	inline Float8 Add(const Float8 a, const Float8 b) { return { _mm256_add_ps(a.v, b.v) }; }
	inline Float8 Sub(const Float8 a, const Float8 b) { return { _mm256_sub_ps(a.v, b.v) }; }
	inline Float8 Mul(const Float8 a, const Float8 b) { return { _mm256_mul_ps(a.v, b.v) }; }
	inline Float8 Div(const Float8 a, const Float8 b) { return { _mm256_div_ps(a.v, b.v) }; }
	inline Float8 Neg(const Float8 a) { return { _mm256_xor_ps(a.v, _mm256_set1_ps(-0.0f)) }; }
	inline Float8 Min(const Float8 a, const Float8 b) { return { _mm256_min_ps(a.v, b.v) }; }
	inline Float8 Max(const Float8 a, const Float8 b) { return { _mm256_max_ps(a.v, b.v) }; }
	inline Float8 Abs(const Float8 a) { return { _mm256_andnot_ps(_mm256_set1_ps(-0.0f), a.v) }; }
	inline Float8 Sqrt(const Float8 a) { return { _mm256_sqrt_ps(a.v) }; }

	// a * b + c. One rounding with FMA, two without (see QT_SIMD_FMA).
	inline Float8 MulAdd(const Float8 a, const Float8 b, const Float8 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm256_fmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm256_add_ps(_mm256_mul_ps(a.v, b.v), c.v) };
#endif
	}

	// c - a * b.
	inline Float8 NegMulAdd(const Float8 a, const Float8 b, const Float8 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm256_fnmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm256_sub_ps(c.v, _mm256_mul_ps(a.v, b.v)) };
#endif
	}

	// Ordered comparisons: false when either side is NaN.
	inline Mask8 Less(const Float8 a, const Float8 b) { return { _mm256_cmp_ps(a.v, b.v, _CMP_LT_OQ) }; }
	inline Mask8 LessEqual(const Float8 a, const Float8 b) { return { _mm256_cmp_ps(a.v, b.v, _CMP_LE_OQ) }; }
	inline Mask8 Greater(const Float8 a, const Float8 b) { return { _mm256_cmp_ps(a.v, b.v, _CMP_GT_OQ) }; }
	inline Mask8 GreaterEqual(const Float8 a, const Float8 b) { return { _mm256_cmp_ps(a.v, b.v, _CMP_GE_OQ) }; }
	inline Mask8 Equal(const Float8 a, const Float8 b) { return { _mm256_cmp_ps(a.v, b.v, _CMP_EQ_OQ) }; }

	inline Mask8 And(const Mask8 a, const Mask8 b) { return { _mm256_and_ps(a.v, b.v) }; }
	inline Mask8 Or(const Mask8 a, const Mask8 b) { return { _mm256_or_ps(a.v, b.v) }; }
	inline Mask8 AndNot(const Mask8 a, const Mask8 b) { return { _mm256_andnot_ps(b.v, a.v) }; }   // a && !b
	inline Mask8 Not(const Mask8 a) { return { _mm256_xor_ps(a.v, _mm256_castsi256_ps(_mm256_set1_epi32(-1))) }; }

	// Per lane: mask ? a : b.
	inline Float8 Select(const Mask8 mask, const Float8 a, const Float8 b) { return { _mm256_blendv_ps(b.v, a.v, mask.v) }; }

	// One bit per lane, bit 0 = lane 0.
	inline int MoveMask(const Mask8 mask) { return _mm256_movemask_ps(mask.v); }
	inline bool Any(const Mask8 mask) { return _mm256_movemask_ps(mask.v) != 0; }
	inline bool All(const Mask8 mask) { return _mm256_movemask_ps(mask.v) == 0xFF; }

	// 8 rows of 4 floats ({x, y, z, w} each, 16 bytes readable) into 4 columns: all x, all y, all z, all w.
	inline void LoadColumns(const float* const* rows, Float8& c0, Float8& c1, Float8& c2, Float8& c3)
	{
		// Rows 0-3 in the low halves, rows 4-7 in the high halves: then a 4x4 transpose inside each half.
		const __m256 r0 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(rows[0])), _mm_loadu_ps(rows[4]), 1);
		const __m256 r1 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(rows[1])), _mm_loadu_ps(rows[5]), 1);
		const __m256 r2 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(rows[2])), _mm_loadu_ps(rows[6]), 1);
		const __m256 r3 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(rows[3])), _mm_loadu_ps(rows[7]), 1);

		const __m256 t0 = _mm256_unpacklo_ps(r0, r1);   // x0 x1 y0 y1 | x4 x5 y4 y5
		const __m256 t1 = _mm256_unpackhi_ps(r0, r1);   // z0 z1 w0 w1 | z4 z5 w4 w5
		const __m256 t2 = _mm256_unpacklo_ps(r2, r3);   // x2 x3 y2 y3 | x6 x7 y6 y7
		const __m256 t3 = _mm256_unpackhi_ps(r2, r3);   // z2 z3 w2 w3 | z6 z7 w6 w7

		c0.v = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(1, 0, 1, 0));   // x0 .. x7
		c1.v = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(3, 2, 3, 2));   // y0 .. y7
		c2.v = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(1, 0, 1, 0));   // z0 .. z7
		c3.v = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(3, 2, 3, 2));   // w0 .. w7
	}

	// The reverse of LoadColumns, writing only the first 'count' rows.
	inline void StoreColumns(const Float8 c0, const Float8 c1, const Float8 c2, const Float8 c3, float* const* rows, const int count)
	{
		const __m256 t0 = _mm256_unpacklo_ps(c0.v, c1.v);   // x0 y0 x1 y1 | x4 y4 x5 y5
		const __m256 t1 = _mm256_unpackhi_ps(c0.v, c1.v);   // x2 y2 x3 y3 | x6 y6 x7 y7
		const __m256 t2 = _mm256_unpacklo_ps(c2.v, c3.v);   // z0 w0 z1 w1 | z4 w4 z5 w5
		const __m256 t3 = _mm256_unpackhi_ps(c2.v, c3.v);   // z2 w2 z3 w3 | z6 w6 z7 w7

		const __m256 r0 = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(1, 0, 1, 0));   // row 0 | row 4
		const __m256 r1 = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(3, 2, 3, 2));   // row 1 | row 5
		const __m256 r2 = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(1, 0, 1, 0));   // row 2 | row 6
		const __m256 r3 = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(3, 2, 3, 2));   // row 3 | row 7

		const __m128 out[8] = {
			_mm256_castps256_ps128(r0), _mm256_castps256_ps128(r1), _mm256_castps256_ps128(r2), _mm256_castps256_ps128(r3),
			_mm256_extractf128_ps(r0, 1), _mm256_extractf128_ps(r1, 1), _mm256_extractf128_ps(r2, 1), _mm256_extractf128_ps(r3, 1) };

		for (int i = 0; i < count; i++)
			_mm_storeu_ps(rows[i], out[i]);
	}
}