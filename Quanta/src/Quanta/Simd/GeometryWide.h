#pragma once

#include <Quanta/Simd/Wide.h>

namespace Quanta::Simd
{
	// atan2 for every lane, within about 1e-5 rad. atan2(0, 0) is 0.
	template <typename F>
	inline F Atan2(const F y, const F x)
	{
		using Ops = WideOps<F>;

		const F ax = Abs(x);
		const F ay = Abs(y);
		const F high = Max(ax, ay);
		const F low = Min(ax, ay);

		const F t = Select(Greater(high, Ops::Zero()), low / Select(Greater(high, Ops::Zero()), high, Ops::Splat(1.0f)), Ops::Zero());
		const F t2 = t * t;
		F r = MulAdd(t2, Ops::Splat(0.0208351f), Ops::Splat(-0.0851330f));
		r = MulAdd(t2, r, Ops::Splat(0.1801410f));
		r = MulAdd(t2, r, Ops::Splat(-0.3302995f));
		r = MulAdd(t2, r, Ops::Splat(0.9998660f));
		r = r * t;

		// Back to the full circle.
		r = Select(Greater(ay, ax), Ops::Splat(1.57079632679f) - r, r);
		r = Select(Less(x, Ops::Zero()), Ops::Splat(3.14159265359f) - r, r);
		return Select(Less(y, Ops::Zero()), -r, r);
	}
}