#pragma once

// AArch64 NEON backend. Only included from Float4.h.

namespace Quanta::Simd
{
	// 4 float lanes in one NEON register. Used horizontally (one Vector3 in x, y, z) or vertically (4 values).
	struct Float4
	{
		float32x4_t v;
	};

	// The result of a comparison: per lane all ones (true) or all zeros (false).
	// Opaque: only use it through And, Or, AndNot, Not, Select, MoveMask, Any, All.
	struct Mask4
	{
		uint32x4_t v;
	};

	inline Float4 Zero() { return { vdupq_n_f32(0.0f) }; }
	inline Float4 Splat(const float value) { return { vdupq_n_f32(value) }; }

	inline Float4 Set(const float x, const float y, const float z, const float w)
	{
		alignas(16) const float t[4] = { x, y, z, w };
		return { vld1q_f32(t) };
	}

	// NEON has no aligned/unaligned distinction: both versions exist to match the other backends.
	inline Float4 Load(const float* data) { return { vld1q_f32(data) }; }
	inline Float4 LoadUnaligned(const float* data) { return { vld1q_f32(data) }; }
	inline void Store(const Float4 a, float* data) { vst1q_f32(data, a.v); }
	inline void StoreUnaligned(const Float4 a, float* data) { vst1q_f32(data, a.v); }

	inline Float4 Add(const Float4 a, const Float4 b) { return { vaddq_f32(a.v, b.v) }; }
	inline Float4 Sub(const Float4 a, const Float4 b) { return { vsubq_f32(a.v, b.v) }; }
	inline Float4 Mul(const Float4 a, const Float4 b) { return { vmulq_f32(a.v, b.v) }; }
	inline Float4 Div(const Float4 a, const Float4 b) { return { vdivq_f32(a.v, b.v) }; }
	inline Float4 Neg(const Float4 a) { return { vnegq_f32(a.v) }; }
	inline Float4 Min(const Float4 a, const Float4 b) { return { vminq_f32(a.v, b.v) }; }
	inline Float4 Max(const Float4 a, const Float4 b) { return { vmaxq_f32(a.v, b.v) }; }
	inline Float4 Abs(const Float4 a) { return { vabsq_f32(a.v) }; }
	inline Float4 Sqrt(const Float4 a) { return { vsqrtq_f32(a.v) }; }

	// a * b + c, always fused on AArch64.
	inline Float4 MulAdd(const Float4 a, const Float4 b, const Float4 c) { return { vfmaq_f32(c.v, a.v, b.v) }; }

	// c - a * b.
	inline Float4 NegMulAdd(const Float4 a, const Float4 b, const Float4 c) { return { vfmsq_f32(c.v, a.v, b.v) }; }

	inline Mask4 Less(const Float4 a, const Float4 b) { return { vcltq_f32(a.v, b.v) }; }
	inline Mask4 LessEqual(const Float4 a, const Float4 b) { return { vcleq_f32(a.v, b.v) }; }
	inline Mask4 Greater(const Float4 a, const Float4 b) { return { vcgtq_f32(a.v, b.v) }; }
	inline Mask4 GreaterEqual(const Float4 a, const Float4 b) { return { vcgeq_f32(a.v, b.v) }; }
	inline Mask4 Equal(const Float4 a, const Float4 b) { return { vceqq_f32(a.v, b.v) }; }

	inline Mask4 And(const Mask4 a, const Mask4 b) { return { vandq_u32(a.v, b.v) }; }
	inline Mask4 Or(const Mask4 a, const Mask4 b) { return { vorrq_u32(a.v, b.v) }; }
	inline Mask4 AndNot(const Mask4 a, const Mask4 b) { return { vbicq_u32(a.v, b.v) }; }   // a && !b
	inline Mask4 Not(const Mask4 a) { return { vmvnq_u32(a.v) }; }

	// Per lane: mask ? a : b.
	inline Float4 Select(const Mask4 mask, const Float4 a, const Float4 b) { return { vbslq_f32(mask.v, a.v, b.v) }; }

	// One bit per lane: bit 0 = x ... bit 3 = w. NEON has no movemask: keep one weight per lane and add them up.
	inline int MoveMask(const Mask4 mask)
	{
		alignas(16) static constexpr uint32_t kWeights[4] = { 1, 2, 4, 8 };
		return (int)vaddvq_u32(vandq_u32(mask.v, vld1q_u32(kWeights)));
	}

	inline bool Any(const Mask4 mask) { return vmaxvq_u32(mask.v) != 0; }
	inline bool All(const Mask4 mask) { return vminvq_u32(mask.v) != 0; }

	// Reorders lanes: Swizzle<1, 2, 0, 3>(a) = (a.y, a.z, a.x, a.w). A byte table lookup (TBL): works for any
	// pattern, on both Clang and MSVC.
	template <int X, int Y, int Z, int W>
	inline Float4 Swizzle(const Float4 a)
	{
		static_assert(X >= 0 && X < 4 && Y >= 0 && Y < 4 && Z >= 0 && Z < 4 && W >= 0 && W < 4, "Lanes are 0..3");

		alignas(16) static constexpr uint8_t kTable[16] =
		{
			X * 4, X * 4 + 1, X * 4 + 2, X * 4 + 3,
			Y * 4, Y * 4 + 1, Y * 4 + 2, Y * 4 + 3,
			Z * 4, Z * 4 + 1, Z * 4 + 2, Z * 4 + 3,
			W * 4, W * 4 + 1, W * 4 + 2, W * 4 + 3,
		};

		return { vreinterpretq_f32_u8(vqtbl1q_u8(vreinterpretq_u8_f32(a.v), vld1q_u8(kTable))) };
	}

	template <int Lane>
	inline Float4 SplatLane(const Float4 a)
	{
		static_assert(Lane >= 0 && Lane < 4, "Lanes are 0..3");
		return { vdupq_laneq_f32(a.v, Lane) };
	}

	template <int Lane>
	inline float GetLane(const Float4 a)
	{
		static_assert(Lane >= 0 && Lane < 4, "Lanes are 0..3");
		return vgetq_lane_f32(a.v, Lane);
	}

	inline float GetX(const Float4 a) { return vgetq_lane_f32(a.v, 0); }

	// Turns 4 rows into 4 columns. Gathers 4 AoS items ({x, y, z, w} each) into SoA (all x, all y, ...) and back.
	inline void Transpose(Float4& r0, Float4& r1, Float4& r2, Float4& r3)
	{
		const float32x4x2_t t01 = vtrnq_f32(r0.v, r1.v);   // (r0.x, r1.x, r0.z, r1.z), (r0.y, r1.y, r0.w, r1.w)
		const float32x4x2_t t23 = vtrnq_f32(r2.v, r3.v);   // (r2.x, r3.x, r2.z, r3.z), (r2.y, r3.y, r2.w, r3.w)

		r0.v = vcombine_f32(vget_low_f32(t01.val[0]), vget_low_f32(t23.val[0]));    // x
		r1.v = vcombine_f32(vget_low_f32(t01.val[1]), vget_low_f32(t23.val[1]));    // y
		r2.v = vcombine_f32(vget_high_f32(t01.val[0]), vget_high_f32(t23.val[0]));   // z
		r3.v = vcombine_f32(vget_high_f32(t01.val[1]), vget_high_f32(t23.val[1]));   // w
	}

	// x, y, z only.
	inline float Dot3(const Float4 a, const Float4 b)
	{
		const float32x4_t m = vmulq_f32(a.v, b.v);
		return vaddvq_f32(vsetq_lane_f32(0.0f, m, 3));
	}

	// a.xyz with b.w.
	inline Float4 WithW(const Float4 a, const Float4 b) { return { vcopyq_laneq_f32(a.v, 3, b.v, 3) }; }
}