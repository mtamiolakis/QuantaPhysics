#pragma once

#include <Quanta/Simd/Wide.h>
#include <Quanta/Math/Math.h>

namespace Quanta::Simd
{

	// Wide Vector3 with kLanes<F> lanes 
	template <typename F>
	struct Vector3Wide
	{
		F x, y, z;

		static Vector3Wide Zero()
		{
			const F zero = WideOps<F>::Zero();
			return { zero, zero, zero };
		}

		// The same vector in every lane.
		static Vector3Wide Splat(const Math::Vector3& v)
		{
			return { WideOps<F>::Splat(v.x), WideOps<F>::Splat(v.y), WideOps<F>::Splat(v.z) };
		}
	};

#pragma region Operators

	template <typename F> inline Vector3Wide<F> operator+(const Vector3Wide<F>& a, const Vector3Wide<F>& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
	template <typename F> inline Vector3Wide<F> operator-(const Vector3Wide<F>& a, const Vector3Wide<F>& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
	template <typename F> inline Vector3Wide<F> operator-(const Vector3Wide<F>& a) { return { -a.x, -a.y, -a.z }; }

	// Each lane's vector scaled by that lane's value of s.
	template <typename F> inline Vector3Wide<F> operator*(const Vector3Wide<F>& a, const F s) { return { a.x * s, a.y * s, a.z * s }; }
	template <typename F> inline Vector3Wide<F> operator*(const F s, const Vector3Wide<F>& a) { return { a.x * s, a.y * s, a.z * s }; }

	template <typename F> inline Vector3Wide<F>& operator+=(Vector3Wide<F>& a, const Vector3Wide<F>& b) { a = a + b; return a; }
	template <typename F> inline Vector3Wide<F>& operator-=(Vector3Wide<F>& a, const Vector3Wide<F>& b) { a = a - b; return a; }

#pragma endregion

#pragma region Functions

	// a * s + b per lane: one FMA per component where available.
	template <typename F>
	inline Vector3Wide<F> MulAdd(const Vector3Wide<F>& a, const F s, const Vector3Wide<F>& b)
	{
		return { MulAdd(a.x, s, b.x), MulAdd(a.y, s, b.y), MulAdd(a.z, s, b.z) };
	}

	template <typename F>
	inline F Dot(const Vector3Wide<F>& a, const Vector3Wide<F>& b)
	{
		return MulAdd(a.x, b.x, MulAdd(a.y, b.y, a.z * b.z));
	}

	template <typename F>
	inline F LengthSquared(const Vector3Wide<F>& a)
	{
		return Dot(a, a);
	}

	template <typename F>
	inline F Length(const Vector3Wide<F>& a)
	{
		return Sqrt(Dot(a, a));
	}

	template <typename F>
	inline Vector3Wide<F> Cross(const Vector3Wide<F>& a, const Vector3Wide<F>& b)
	{
		return {
			NegMulAdd(a.z, b.y, a.y * b.z),    // a.y * b.z - a.z * b.y
			NegMulAdd(a.x, b.z, a.z * b.x),    // a.z * b.x - a.x * b.z
			NegMulAdd(a.y, b.x, a.x * b.y) };  // a.x * b.y - a.y * b.x
	}

	// Per lane: mask ? a : b.
	template <typename F>
	inline Vector3Wide<F> Select(const typename WideOps<F>::Mask mask, const Vector3Wide<F>& a, const Vector3Wide<F>& b)
	{
		return { Select(mask, a.x, b.x), Select(mask, a.y, b.y), Select(mask, a.z, b.z) };
	}
#pragma endregion
}