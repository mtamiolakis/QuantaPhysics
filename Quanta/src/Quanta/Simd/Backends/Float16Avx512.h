#pragma once

// AVX-512F backend for 16-lane registers. Only included from Float16.h.
// Uses only AVX-512F instructions: the base set every AVX-512 CPU has.

namespace Quanta::Simd
{
	// 16 float lanes in one AVX-512 register. Used vertically: one value of 16 different items.
	struct Float16
	{
		__m512 v;
	};

	// The result of a comparison: one bit per lane, in an AVX-512 mask register.
	// Opaque: only use it through And, Or, AndNot, Not, Select, MoveMask, Any, All.
	struct Mask16
	{
		__mmask16 v;
	};

	// The width is in the name: an overload can't differ by return type alone.
	inline Float16 Zero16() { return { _mm512_setzero_ps() }; }
	inline Float16 Splat16(const float value) { return { _mm512_set1_ps(value) }; }

	// 'data' must be 64-byte aligned.
	inline Float16 Load16(const float* data) { return { _mm512_load_ps(data) }; }
	inline Float16 LoadUnaligned16(const float* data) { return { _mm512_loadu_ps(data) }; }
	inline void Store(const Float16 a, float* data) { _mm512_store_ps(data, a.v); }
	inline void StoreUnaligned(const Float16 a, float* data) { _mm512_storeu_ps(data, a.v); }

	inline Float16 Add(const Float16 a, const Float16 b) { return { _mm512_add_ps(a.v, b.v) }; }
	inline Float16 Sub(const Float16 a, const Float16 b) { return { _mm512_sub_ps(a.v, b.v) }; }
	inline Float16 Mul(const Float16 a, const Float16 b) { return { _mm512_mul_ps(a.v, b.v) }; }
	inline Float16 Div(const Float16 a, const Float16 b) { return { _mm512_div_ps(a.v, b.v) }; }
	inline Float16 Min(const Float16 a, const Float16 b) { return { _mm512_min_ps(a.v, b.v) }; }
	inline Float16 Max(const Float16 a, const Float16 b) { return { _mm512_max_ps(a.v, b.v) }; }
	inline Float16 Abs(const Float16 a) { return { _mm512_abs_ps(a.v) }; }
	inline Float16 Sqrt(const Float16 a) { return { _mm512_sqrt_ps(a.v) }; }

	// Flips the sign bit. The float xor (_mm512_xor_ps) needs AVX-512DQ, so this uses the integer one.
	inline Float16 Neg(const Float16 a)
	{
		return { _mm512_castsi512_ps(_mm512_xor_si512(_mm512_castps_si512(a.v), _mm512_set1_epi32((int)0x80000000))) };
	}

	// a * b + c. One rounding with FMA, two without (see QT_SIMD_FMA).
	inline Float16 MulAdd(const Float16 a, const Float16 b, const Float16 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm512_fmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm512_add_ps(_mm512_mul_ps(a.v, b.v), c.v) };
#endif
	}

	// c - a * b.
	inline Float16 NegMulAdd(const Float16 a, const Float16 b, const Float16 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm512_fnmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm512_sub_ps(c.v, _mm512_mul_ps(a.v, b.v)) };
#endif
	}

	// Ordered comparisons: false when either side is NaN.
	inline Mask16 Less(const Float16 a, const Float16 b) { return { _mm512_cmp_ps_mask(a.v, b.v, _CMP_LT_OQ) }; }
	inline Mask16 LessEqual(const Float16 a, const Float16 b) { return { _mm512_cmp_ps_mask(a.v, b.v, _CMP_LE_OQ) }; }
	inline Mask16 Greater(const Float16 a, const Float16 b) { return { _mm512_cmp_ps_mask(a.v, b.v, _CMP_GT_OQ) }; }
	inline Mask16 GreaterEqual(const Float16 a, const Float16 b) { return { _mm512_cmp_ps_mask(a.v, b.v, _CMP_GE_OQ) }; }
	inline Mask16 Equal(const Float16 a, const Float16 b) { return { _mm512_cmp_ps_mask(a.v, b.v, _CMP_EQ_OQ) }; }

	inline Mask16 And(const Mask16 a, const Mask16 b) { return { (__mmask16)(a.v & b.v) }; }
	inline Mask16 Or(const Mask16 a, const Mask16 b) { return { (__mmask16)(a.v | b.v) }; }
	inline Mask16 AndNot(const Mask16 a, const Mask16 b) { return { (__mmask16)(a.v & ~b.v) }; }   // a && !b
	inline Mask16 Not(const Mask16 a) { return { (__mmask16)~a.v }; }

	// Per lane: mask ? a : b.
	inline Float16 Select(const Mask16 mask, const Float16 a, const Float16 b) { return { _mm512_mask_blend_ps(mask.v, b.v, a.v) }; }

	// One bit per lane, bit 0 = lane 0.
	inline int MoveMask(const Mask16 mask) { return (int)mask.v; }
	inline bool Any(const Mask16 mask) { return mask.v != 0; }
	inline bool All(const Mask16 mask) { return mask.v == 0xFFFF; }

	// 16 rows of 4 floats ({x, y, z, w} each, 16 bytes readable) into 4 columns: all x, all y, all z, all w.
	inline void LoadColumns(const float* const* rows, Float16& c0, Float16& c1, Float16& c2, Float16& c3)
	{
		// r[i] holds rows i, i + 4, i + 8, i + 12 in its four 128-bit blocks. A 4x4 transpose inside each block
		// then leaves block k with rows 4k .. 4k + 3, so the columns come out in row order 0 .. 15.
		__m512 r[4];
		for (int i = 0; i < 4; i++)
		{
			__m512 row = _mm512_castps128_ps512(_mm_loadu_ps(rows[i]));
			row = _mm512_insertf32x4(row, _mm_loadu_ps(rows[i + 4]), 1);
			row = _mm512_insertf32x4(row, _mm_loadu_ps(rows[i + 8]), 2);
			r[i] = _mm512_insertf32x4(row, _mm_loadu_ps(rows[i + 12]), 3);
		}

		const __m512 t0 = _mm512_unpacklo_ps(r[0], r[1]);   // per block: x0 x1 y0 y1
		const __m512 t1 = _mm512_unpackhi_ps(r[0], r[1]);   // per block: z0 z1 w0 w1
		const __m512 t2 = _mm512_unpacklo_ps(r[2], r[3]);   // per block: x2 x3 y2 y3
		const __m512 t3 = _mm512_unpackhi_ps(r[2], r[3]);   // per block: z2 z3 w2 w3

		c0.v = _mm512_shuffle_ps(t0, t2, _MM_SHUFFLE(1, 0, 1, 0));   // x0 .. x15
		c1.v = _mm512_shuffle_ps(t0, t2, _MM_SHUFFLE(3, 2, 3, 2));   // y0 .. y15
		c2.v = _mm512_shuffle_ps(t1, t3, _MM_SHUFFLE(1, 0, 1, 0));   // z0 .. z15
		c3.v = _mm512_shuffle_ps(t1, t3, _MM_SHUFFLE(3, 2, 3, 2));   // w0 .. w15
	}

	// The reverse of LoadColumns, writing only the first 'count' rows.
	inline void StoreColumns(const Float16 c0, const Float16 c1, const Float16 c2, const Float16 c3, float* const* rows, const int count)
	{
		const __m512 t0 = _mm512_unpacklo_ps(c0.v, c1.v);   // per block: x0 y0 x1 y1
		const __m512 t1 = _mm512_unpackhi_ps(c0.v, c1.v);   // per block: x2 y2 x3 y3
		const __m512 t2 = _mm512_unpacklo_ps(c2.v, c3.v);   // per block: z0 w0 z1 w1
		const __m512 t3 = _mm512_unpackhi_ps(c2.v, c3.v);   // per block: z2 w2 z3 w3

		// Block k of r[i] is row 4k + i.
		const __m512 r[4] = {
			_mm512_shuffle_ps(t0, t2, _MM_SHUFFLE(1, 0, 1, 0)),
			_mm512_shuffle_ps(t0, t2, _MM_SHUFFLE(3, 2, 3, 2)),
			_mm512_shuffle_ps(t1, t3, _MM_SHUFFLE(1, 0, 1, 0)),
			_mm512_shuffle_ps(t1, t3, _MM_SHUFFLE(3, 2, 3, 2)) };

		for (int row = 0; row < count; row++)
		{
			const __m512 source = r[row & 3];

			// The block number must be a compile-time constant.
			__m128 value;
			switch (row >> 2)
			{
			case 0: value = _mm512_castps512_ps128(source); break;
			case 1: value = _mm512_extractf32x4_ps(source, 1); break;
			case 2: value = _mm512_extractf32x4_ps(source, 2); break;
			default: value = _mm512_extractf32x4_ps(source, 3); break;
			}

			_mm_storeu_ps(rows[row], value);
		}
	}
}