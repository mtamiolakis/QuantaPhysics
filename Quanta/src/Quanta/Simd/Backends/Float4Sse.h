#pragma once

// SSE4.1 backend. Only included from Float4.h.

namespace Quanta::Simd
{
	// 4 float lanes in one SSE register. Used horizontally (one Vector3 in x, y, z) or vertically (4 values).
	struct Float4
	{
		__m128 v;
	};

	// The result of a comparison: per lane all ones (true) or all zeros (false).
	// Opaque: only use it through And, Or, AndNot, Not, Select, MoveMask, Any, All.
	struct Mask4
	{
		__m128 v;
	};

	inline Float4 Zero() { return { _mm_setzero_ps() }; }
	inline Float4 Splat(const float value) { return { _mm_set1_ps(value) }; }
	inline Float4 Set(const float x, const float y, const float z, const float w) { return { _mm_setr_ps(x, y, z, w) }; }

	// 'data' must be 16-byte aligned.
	inline Float4 Load(const float* data) { return { _mm_load_ps(data) }; }
	inline Float4 LoadUnaligned(const float* data) { return { _mm_loadu_ps(data) }; }
	inline void Store(const Float4 a, float* data) { _mm_store_ps(data, a.v); }
	inline void StoreUnaligned(const Float4 a, float* data) { _mm_storeu_ps(data, a.v); }

	inline Float4 Add(const Float4 a, const Float4 b) { return { _mm_add_ps(a.v, b.v) }; }
	inline Float4 Sub(const Float4 a, const Float4 b) { return { _mm_sub_ps(a.v, b.v) }; }
	inline Float4 Mul(const Float4 a, const Float4 b) { return { _mm_mul_ps(a.v, b.v) }; }
	inline Float4 Div(const Float4 a, const Float4 b) { return { _mm_div_ps(a.v, b.v) }; }
	inline Float4 Neg(const Float4 a) { return { _mm_xor_ps(a.v, _mm_set1_ps(-0.0f)) }; }
	inline Float4 Min(const Float4 a, const Float4 b) { return { _mm_min_ps(a.v, b.v) }; }
	inline Float4 Max(const Float4 a, const Float4 b) { return { _mm_max_ps(a.v, b.v) }; }
	inline Float4 Abs(const Float4 a) { return { _mm_andnot_ps(_mm_set1_ps(-0.0f), a.v) }; }
	inline Float4 Sqrt(const Float4 a) { return { _mm_sqrt_ps(a.v) }; }

	// a * b + c. One rounding with FMA, two without: results differ slightly between builds (see QT_SIMD_FMA).
	inline Float4 MulAdd(const Float4 a, const Float4 b, const Float4 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm_fmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm_add_ps(_mm_mul_ps(a.v, b.v), c.v) };
#endif
	}

	// c - a * b.
	inline Float4 NegMulAdd(const Float4 a, const Float4 b, const Float4 c)
	{
#if defined(QT_SIMD_FMA)
		return { _mm_fnmadd_ps(a.v, b.v, c.v) };
#else
		return { _mm_sub_ps(c.v, _mm_mul_ps(a.v, b.v)) };
#endif
	}

	inline Mask4 Less(const Float4 a, const Float4 b) { return { _mm_cmplt_ps(a.v, b.v) }; }
	inline Mask4 LessEqual(const Float4 a, const Float4 b) { return { _mm_cmple_ps(a.v, b.v) }; }
	inline Mask4 Greater(const Float4 a, const Float4 b) { return { _mm_cmpgt_ps(a.v, b.v) }; }
	inline Mask4 GreaterEqual(const Float4 a, const Float4 b) { return { _mm_cmpge_ps(a.v, b.v) }; }
	inline Mask4 Equal(const Float4 a, const Float4 b) { return { _mm_cmpeq_ps(a.v, b.v) }; }

	inline Mask4 And(const Mask4 a, const Mask4 b) { return { _mm_and_ps(a.v, b.v) }; }
	inline Mask4 Or(const Mask4 a, const Mask4 b) { return { _mm_or_ps(a.v, b.v) }; }
	inline Mask4 AndNot(const Mask4 a, const Mask4 b) { return { _mm_andnot_ps(b.v, a.v) }; }   // a && !b
	inline Mask4 Not(const Mask4 a) { return { _mm_xor_ps(a.v, _mm_castsi128_ps(_mm_set1_epi32(-1))) }; }

	// Per lane: mask ? a : b.
	inline Float4 Select(const Mask4 mask, const Float4 a, const Float4 b) { return { _mm_blendv_ps(b.v, a.v, mask.v) }; }

	// One bit per lane: bit 0 = x ... bit 3 = w.
	inline int MoveMask(const Mask4 mask) { return _mm_movemask_ps(mask.v); }
	inline bool Any(const Mask4 mask) { return _mm_movemask_ps(mask.v) != 0; }
	inline bool All(const Mask4 mask) { return _mm_movemask_ps(mask.v) == 0b1111; }

	// Reorders lanes: Swizzle<1, 2, 0, 3>(a) = (a.y, a.z, a.x, a.w).
	template <int X, int Y, int Z, int W>
	inline Float4 Swizzle(const Float4 a)
	{
		static_assert(X >= 0 && X < 4 && Y >= 0 && Y < 4 && Z >= 0 && Z < 4 && W >= 0 && W < 4, "Lanes are 0..3");
		return { _mm_shuffle_ps(a.v, a.v, _MM_SHUFFLE(W, Z, Y, X)) };
	}

	template <int Lane>
	inline Float4 SplatLane(const Float4 a) { return Swizzle<Lane, Lane, Lane, Lane>(a); }

	template <int Lane>
	inline float GetLane(const Float4 a) { return _mm_cvtss_f32(SplatLane<Lane>(a).v); }

	inline float GetX(const Float4 a) { return _mm_cvtss_f32(a.v); }

	// Turns 4 rows into 4 columns. Gathers 4 AoS items ({x, y, z, w} each) into SoA (all x, all y, ...) and back.
	inline void Transpose(Float4& r0, Float4& r1, Float4& r2, Float4& r3)
	{
		_MM_TRANSPOSE4_PS(r0.v, r1.v, r2.v, r3.v);
	}

	// x, y, z only.
	inline float Dot3(const Float4 a, const Float4 b)
	{
		const __m128 m = _mm_mul_ps(a.v, b.v);
		const __m128 y = _mm_shuffle_ps(m, m, _MM_SHUFFLE(1, 1, 1, 1));
		const __m128 z = _mm_shuffle_ps(m, m, _MM_SHUFFLE(2, 2, 2, 2));
		return _mm_cvtss_f32(_mm_add_ss(_mm_add_ss(m, y), z));
	}

	// a.xyz with b.w.
	inline Float4 WithW(const Float4 a, const Float4 b) { return { _mm_blend_ps(a.v, b.v, 0b1000) }; }
}