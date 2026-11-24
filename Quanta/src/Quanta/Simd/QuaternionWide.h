#pragma once

#include <Quanta/Simd/Vector3Wide.h>

namespace Quanta::Simd
{
	// Wide quaternion with kLanes<F> lanes
	template <typename F>
	struct QuaternionWide
	{
		F x, y, z, w;

		static QuaternionWide Identity()
		{
			const F zero = WideOps<F>::Zero();
			return { zero, zero, zero, WideOps<F>::Splat(1.0f) };
		}

		// The same quaternion in every lane.
		static QuaternionWide Splat(const Math::Quaternion& q)
		{
			return { WideOps<F>::Splat(q.x), WideOps<F>::Splat(q.y), WideOps<F>::Splat(q.z), WideOps<F>::Splat(q.w) };
		}
	};

	// The Hamilton product a * b.
	template <typename F>
	inline QuaternionWide<F> operator*(const QuaternionWide<F>& a, const QuaternionWide<F>& b)
	{
		return {
			NegMulAdd(a.z, b.y, MulAdd(a.w, b.x, MulAdd(a.x, b.w, a.y * b.z))),
			NegMulAdd(a.x, b.z, MulAdd(a.w, b.y, MulAdd(a.y, b.w, a.z * b.x))),
			NegMulAdd(a.y, b.x, MulAdd(a.w, b.z, MulAdd(a.z, b.w, a.x * b.y))),
			NegMulAdd(a.z, b.z, NegMulAdd(a.y, b.y, NegMulAdd(a.x, b.x, a.w * b.w))) };
	}

	// The inverse of a unit quaternion.
	template <typename F>
	inline QuaternionWide<F> Conjugate(const QuaternionWide<F>& q)
	{
		return { -q.x, -q.y, -q.z, q.w };
	}

	// Rotates a vector by a unit quaternion.
	template <typename F>
	inline Vector3Wide<F> Rotate(const QuaternionWide<F>& q, const Vector3Wide<F>& v)
	{
		const Vector3Wide<F> axis = { q.x, q.y, q.z };
		const Vector3Wide<F> t = Cross(axis, v) * WideOps<F>::Splat(2.0f);
		return v + q.w * t + Cross(axis, t);
	}

	// Per lane: mask ? a : b.
	template <typename F>
	inline QuaternionWide<F> Select(const typename WideOps<F>::Mask mask, const QuaternionWide<F>& a, const QuaternionWide<F>& b)
	{
		return { Select(mask, a.x, b.x), Select(mask, a.y, b.y), Select(mask, a.z, b.z), Select(mask, a.w, b.w) };
	}

	// Scaled to unit length. Lanes with no length become the identity.
	template <typename F>
	inline QuaternionWide<F> Normalized(const QuaternionWide<F>& q)
	{
		using Ops = WideOps<F>;

		const F lengthSqr = MulAdd(q.x, q.x, MulAdd(q.y, q.y, MulAdd(q.z, q.z, q.w * q.w)));
		const auto valid = GreaterEqual(lengthSqr, Ops::Splat(1e-12f));

		// Invalid lanes divide by 1, so nothing turns into infinity or NaN.
		const F invLength = Ops::Splat(1.0f) / Sqrt(Select(valid, lengthSqr, Ops::Splat(1.0f)));
		const QuaternionWide<F> scaled = { q.x * invLength, q.y * invLength, q.z * invLength, q.w * invLength };

		return Select(valid, scaled, QuaternionWide<F>::Identity());
	}
}