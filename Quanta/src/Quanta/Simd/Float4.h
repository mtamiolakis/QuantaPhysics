#pragma once

#include <Quanta/Simd/SimdConfig.h>
#include <Quanta/Math/Math.h>

#include <cmath>
#include <cstdint>

// Each backend defines Float4, Mask4 and the primitive operations:
// Zero, Splat, Set, Load, LoadUnaligned, Store, StoreUnaligned,
// Add, Sub, Mul, Div, Neg, Min, Max, Abs, Sqrt, MulAdd, NegMulAdd,
// Less, LessEqual, Greater, GreaterEqual, Equal, And, Or, AndNot, Not, Select, MoveMask, Any, All,
// Swizzle, SplatLane, GetLane, GetX, Transpose, Dot3, WithW.
#if defined(QT_SIMD_SSE4)
#include <Quanta/Simd/Backends/Float4Sse.h>
#elif defined(QT_SIMD_NEON)
#include <Quanta/Simd/Backends/Float4Neon.h>
#else
#include <Quanta/Simd/Backends/Float4Scalar.h>
#endif

namespace Quanta::Simd
{
#pragma region Operators

	inline Float4 operator+(const Float4 a, const Float4 b) { return Add(a, b); }
	inline Float4 operator-(const Float4 a, const Float4 b) { return Sub(a, b); }
	inline Float4 operator*(const Float4 a, const Float4 b) { return Mul(a, b); }
	inline Float4 operator/(const Float4 a, const Float4 b) { return Div(a, b); }
	inline Float4 operator-(const Float4 a) { return Neg(a); }

	inline Float4 operator*(const Float4 a, const float s) { return Mul(a, Splat(s)); }
	inline Float4 operator*(const float s, const Float4 a) { return Mul(a, Splat(s)); }
	inline Float4 operator/(const Float4 a, const float s) { return Div(a, Splat(s)); }

	inline Float4& operator+=(Float4& a, const Float4 b) { a = Add(a, b); return a; }
	inline Float4& operator-=(Float4& a, const Float4 b) { a = Sub(a, b); return a; }
	inline Float4& operator*=(Float4& a, const Float4 b) { a = Mul(a, b); return a; }
	inline Float4& operator*=(Float4& a, const float s) { a = Mul(a, Splat(s)); return a; }

#pragma endregion

#pragma region Conversion

	// Copies z into w, so whole-register operations (divisions, square roots) never produce garbage in the
	// unused lane.
	inline Float4 Load(const Math::Vector3& vector)
	{
		return Set(vector.x, vector.y, vector.z, vector.z);
	}

	inline Math::Vector3 ToVector3(const Float4 a)
	{
		alignas(16) float t[4];
		Store(a, t);
		return Math::Vector3(t[0], t[1], t[2]);
	}

#pragma endregion

#pragma region Shared

	inline Float4 Clamp(const Float4 a, const Float4 low, const Float4 high)
	{
		return Min(Max(a, low), high);
	}

	// For horizontal use: ignore the w lane.
	inline bool AnyXYZ(const Mask4 mask) { return (MoveMask(mask) & 0b0111) != 0; }
	inline bool AllXYZ(const Mask4 mask) { return (MoveMask(mask) & 0b0111) == 0b0111; }

	// (a * b.yzx - a.yzx * b).yzx: three swizzles instead of four.
	inline Float4 Cross3(const Float4 a, const Float4 b)
	{
		const Float4 aYZX = Swizzle<1, 2, 0, 3>(a);
		const Float4 bYZX = Swizzle<1, 2, 0, 3>(b);
		return Swizzle<1, 2, 0, 3>(Sub(Mul(a, bYZX), Mul(aYZX, b)));
	}

	inline float LengthSquared3(const Float4 a)
	{
		return Dot3(a, a);
	}

	inline float Length3(const Float4 a)
	{
		return std::sqrt(Dot3(a, a));
	}

#pragma endregion

#pragma region Columns

	// 4 rows of 4 floats ({x, y, z, w} each, 16 bytes readable) into 4 columns: all x, all y, all z, all w.
	// Gathers 4 items stored one after another (AoS) into wide form (SoA).
	inline void LoadColumns(const float* const* rows, Float4& c0, Float4& c1, Float4& c2, Float4& c3)
	{
		c0 = LoadUnaligned(rows[0]);
		c1 = LoadUnaligned(rows[1]);
		c2 = LoadUnaligned(rows[2]);
		c3 = LoadUnaligned(rows[3]);
		Transpose(c0, c1, c2, c3);
	}

	// The reverse of LoadColumns, writing only the first 'count' rows.
	inline void StoreColumns(Float4 c0, Float4 c1, Float4 c2, Float4 c3, float* const* rows, const int count)
	{
		Transpose(c0, c1, c2, c3);
		const Float4 out[4] = { c0, c1, c2, c3 };
		for (int i = 0; i < count; i++)
			StoreUnaligned(out[i], rows[i]);
	}

#pragma endregion
}