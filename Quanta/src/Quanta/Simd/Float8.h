#pragma once

#include <Quanta/Simd/SimdConfig.h>

// Float8 exists only where the compiler targets AVX2: the whole build (/arch:AVX2 or /arch:AVX512),
// or a single file compiled for it.
#if defined(__AVX2__)
#include <Quanta/Simd/Backends/Float8Avx.h>

namespace Quanta::Simd
{
#pragma region Operators

	inline Float8 operator+(const Float8 a, const Float8 b) { return Add(a, b); }
	inline Float8 operator-(const Float8 a, const Float8 b) { return Sub(a, b); }
	inline Float8 operator*(const Float8 a, const Float8 b) { return Mul(a, b); }
	inline Float8 operator/(const Float8 a, const Float8 b) { return Div(a, b); }
	inline Float8 operator-(const Float8 a) { return Neg(a); }

	inline Float8 operator*(const Float8 a, const float s) { return Mul(a, Splat8(s)); }
	inline Float8 operator*(const float s, const Float8 a) { return Mul(a, Splat8(s)); }
	inline Float8 operator/(const Float8 a, const float s) { return Div(a, Splat8(s)); }

	inline Float8& operator+=(Float8& a, const Float8 b) { a = Add(a, b); return a; }
	inline Float8& operator-=(Float8& a, const Float8 b) { a = Sub(a, b); return a; }
	inline Float8& operator*=(Float8& a, const Float8 b) { a = Mul(a, b); return a; }
	inline Float8& operator*=(Float8& a, const float s) { a = Mul(a, Splat8(s)); return a; }

#pragma endregion

#pragma region Shared

	inline Float8 Clamp(const Float8 a, const Float8 low, const Float8 high)
	{
		return Min(Max(a, low), high);
	}

#pragma endregion
}
#endif