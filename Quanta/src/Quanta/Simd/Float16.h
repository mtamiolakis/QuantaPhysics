#pragma once

#include <Quanta/Simd/SimdConfig.h>

// Float16 exists only where the compiler targets AVX-512F: the whole build (/arch:AVX512),
// or a single file compiled for it.
#if defined(__AVX512F__)
#include <Quanta/Simd/Backends/Float16Avx512.h>

namespace Quanta::Simd
{
#pragma region Operators

	inline Float16 operator+(const Float16 a, const Float16 b) { return Add(a, b); }
	inline Float16 operator-(const Float16 a, const Float16 b) { return Sub(a, b); }
	inline Float16 operator*(const Float16 a, const Float16 b) { return Mul(a, b); }
	inline Float16 operator/(const Float16 a, const Float16 b) { return Div(a, b); }
	inline Float16 operator-(const Float16 a) { return Neg(a); }

	inline Float16 operator*(const Float16 a, const float s) { return Mul(a, Splat16(s)); }
	inline Float16 operator*(const float s, const Float16 a) { return Mul(a, Splat16(s)); }
	inline Float16 operator/(const Float16 a, const float s) { return Div(a, Splat16(s)); }

	inline Float16& operator+=(Float16& a, const Float16 b) { a = Add(a, b); return a; }
	inline Float16& operator-=(Float16& a, const Float16 b) { a = Sub(a, b); return a; }
	inline Float16& operator*=(Float16& a, const Float16 b) { a = Mul(a, b); return a; }
	inline Float16& operator*=(Float16& a, const float s) { a = Mul(a, Splat16(s)); return a; }

#pragma endregion

#pragma region Shared

	inline Float16 Clamp(const Float16 a, const Float16 low, const Float16 high)
	{
		return Min(Max(a, low), high);
	}

#pragma endregion
}
#endif