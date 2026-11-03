#pragma once

// Plain C++ reference backend: for checking SIMD kernels, debugging with readable values, and platforms
// without a SIMD backend. Only included from Float4.h.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace Quanta::Simd
{
	struct Float4
	{
		float v[4];
	};

	// Per lane: 0xFFFFFFFF (true) or 0 (false), like the SIMD backends.
	struct Mask4
	{
		uint32_t v[4];
	};

	inline Float4 Zero() { return { { 0.0f, 0.0f, 0.0f, 0.0f } }; }
	inline Float4 Splat(const float value) { return { { value, value, value, value } }; }
	inline Float4 Set(const float x, const float y, const float z, const float w) { return { { x, y, z, w } }; }

	// memcpy, so lanes that hold other types (a BVH child's index in w) are read and written without aliasing issues.
	inline Float4 Load(const float* data) { Float4 r; std::memcpy(r.v, data, sizeof(r.v)); return r; }
	inline Float4 LoadUnaligned(const float* data) { return Load(data); }
	inline void Store(const Float4 a, float* data) { std::memcpy(data, a.v, sizeof(a.v)); }
	inline void StoreUnaligned(const Float4 a, float* data) { Store(a, data); }

	// Applies f to each lane.
	template <typename F>
	inline Float4 PerLane(const Float4 a, const Float4 b, F f)
	{
		return { { f(a.v[0], b.v[0]), f(a.v[1], b.v[1]), f(a.v[2], b.v[2]), f(a.v[3], b.v[3]) } };
	}

	template <typename F>
	inline Float4 PerLane(const Float4 a, F f)
	{
		return { { f(a.v[0]), f(a.v[1]), f(a.v[2]), f(a.v[3]) } };
	}

	template <typename F>
	inline Mask4 CompareLanes(const Float4 a, const Float4 b, F f)
	{
		Mask4 m;
		for (int i = 0; i < 4; i++)
			m.v[i] = f(a.v[i], b.v[i]) ? 0xFFFFFFFFu : 0u;
		return m;
	}

	inline Float4 Add(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return x + y; }); }
	inline Float4 Sub(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return x - y; }); }
	inline Float4 Mul(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return x * y; }); }
	inline Float4 Div(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return x / y; }); }
	inline Float4 Neg(const Float4 a) { return PerLane(a, [](float x) { return -x; }); }
	inline Float4 Min(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return std::min(x, y); }); }
	inline Float4 Max(const Float4 a, const Float4 b) { return PerLane(a, b, [](float x, float y) { return std::max(x, y); }); }
	inline Float4 Abs(const Float4 a) { return PerLane(a, [](float x) { return std::abs(x); }); }
	inline Float4 Sqrt(const Float4 a) { return PerLane(a, [](float x) { return std::sqrt(x); }); }

	// a * b + c.
	inline Float4 MulAdd(const Float4 a, const Float4 b, const Float4 c) { return Add(Mul(a, b), c); }

	// c - a * b.
	inline Float4 NegMulAdd(const Float4 a, const Float4 b, const Float4 c) { return Sub(c, Mul(a, b)); }

	inline Mask4 Less(const Float4 a, const Float4 b) { return CompareLanes(a, b, [](float x, float y) { return x < y; }); }
	inline Mask4 LessEqual(const Float4 a, const Float4 b) { return CompareLanes(a, b, [](float x, float y) { return x <= y; }); }
	inline Mask4 Greater(const Float4 a, const Float4 b) { return CompareLanes(a, b, [](float x, float y) { return x > y; }); }
	inline Mask4 GreaterEqual(const Float4 a, const Float4 b) { return CompareLanes(a, b, [](float x, float y) { return x >= y; }); }
	inline Mask4 Equal(const Float4 a, const Float4 b) { return CompareLanes(a, b, [](float x, float y) { return x == y; }); }

	inline Mask4 And(const Mask4 a, const Mask4 b) { return { { a.v[0] & b.v[0], a.v[1] & b.v[1], a.v[2] & b.v[2], a.v[3] & b.v[3] } }; }
	inline Mask4 Or(const Mask4 a, const Mask4 b) { return { { a.v[0] | b.v[0], a.v[1] | b.v[1], a.v[2] | b.v[2], a.v[3] | b.v[3] } }; }
	inline Mask4 AndNot(const Mask4 a, const Mask4 b) { return { { a.v[0] & ~b.v[0], a.v[1] & ~b.v[1], a.v[2] & ~b.v[2], a.v[3] & ~b.v[3] } }; }   // a && !b
	inline Mask4 Not(const Mask4 a) { return { { ~a.v[0], ~a.v[1], ~a.v[2], ~a.v[3] } }; }

	// Per lane: mask ? a : b.
	inline Float4 Select(const Mask4 mask, const Float4 a, const Float4 b)
	{
		Float4 r;
		for (int i = 0; i < 4; i++)
			r.v[i] = mask.v[i] ? a.v[i] : b.v[i];
		return r;
	}

	// One bit per lane: bit 0 = x ... bit 3 = w.
	inline int MoveMask(const Mask4 mask)
	{
		return (mask.v[0] ? 1 : 0) | (mask.v[1] ? 2 : 0) | (mask.v[2] ? 4 : 0) | (mask.v[3] ? 8 : 0);
	}

	inline bool Any(const Mask4 mask) { return MoveMask(mask) != 0; }
	inline bool All(const Mask4 mask) { return MoveMask(mask) == 0b1111; }

	// Reorders lanes: Swizzle<1, 2, 0, 3>(a) = (a.y, a.z, a.x, a.w).
	template <int X, int Y, int Z, int W>
	inline Float4 Swizzle(const Float4 a)
	{
		static_assert(X >= 0 && X < 4 && Y >= 0 && Y < 4 && Z >= 0 && Z < 4 && W >= 0 && W < 4, "Lanes are 0..3");
		return { { a.v[X], a.v[Y], a.v[Z], a.v[W] } };
	}

	template <int Lane>
	inline Float4 SplatLane(const Float4 a) { return Splat(a.v[Lane]); }

	template <int Lane>
	inline float GetLane(const Float4 a) { return a.v[Lane]; }

	inline float GetX(const Float4 a) { return a.v[0]; }

	// Turns 4 rows into 4 columns. Gathers 4 AoS items ({x, y, z, w} each) into SoA (all x, all y, ...) and back.
	inline void Transpose(Float4& r0, Float4& r1, Float4& r2, Float4& r3)
	{
		const Float4 c0 = { { r0.v[0], r1.v[0], r2.v[0], r3.v[0] } };
		const Float4 c1 = { { r0.v[1], r1.v[1], r2.v[1], r3.v[1] } };
		const Float4 c2 = { { r0.v[2], r1.v[2], r2.v[2], r3.v[2] } };
		const Float4 c3 = { { r0.v[3], r1.v[3], r2.v[3], r3.v[3] } };
		r0 = c0; r1 = c1; r2 = c2; r3 = c3;
	}

	// x, y, z only.
	inline float Dot3(const Float4 a, const Float4 b)
	{
		return a.v[0] * b.v[0] + a.v[1] * b.v[1] + a.v[2] * b.v[2];
	}

	// a.xyz with b.w.
	inline Float4 WithW(const Float4 a, const Float4 b) { return { { a.v[0], a.v[1], a.v[2], b.v[3] } }; }
}