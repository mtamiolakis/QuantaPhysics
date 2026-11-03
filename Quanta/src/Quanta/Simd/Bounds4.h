#pragma once

#include <Quanta/Simd/Float4.h>
#include <Quanta/Math/Math.h>

#include <cfloat>

namespace Quanta::Simd
{
	/// <summary>
	/// An axis aligned bounding box with min and max in one register each. Lanes x, y, z hold the box; lane w is
	/// ignored by every operation, so it can carry data (a BVH child's index or leaf count) loaded from memory.
	/// </summary>
	struct Bounds4
	{
		Float4 min;
		Float4 max;

		// Inverted bounds: combining anything with them gives that thing, and their area is 0.
		static Bounds4 Empty()
		{
			return { Splat(FLT_MAX), Splat(-FLT_MAX) };
		}

		static Bounds4 FromBounds(const Math::Bounds& bounds)
		{
			return { Simd::Load(bounds.min), Simd::Load(bounds.max) };
		}

		static Bounds4 FromPoint(const Float4 point)
		{
			return { point, point };
		}

		static Bounds4 FromMinMax(const Float4 min, const Float4 max)
		{
			return { min, max };
		}

		// Loads 32 bytes laid out as { min.xyz, w; max.xyz, w } (a BVH NodeChild). 'data' must be 16-byte aligned.
		static Bounds4 Load(const float* data)
		{
			return { Simd::Load(data), Simd::Load(data + 4) };
		}

		// Stores min and max into the layout of Load, keeping the w lanes already in memory. 'data' must be
		// 16-byte aligned.
		void Store(float* data) const
		{
			Simd::Store(WithW(min, Simd::Load(data)), data);
			Simd::Store(WithW(max, Simd::Load(data + 4)), data + 4);
		}

		Math::Bounds ToBounds() const
		{
			return Math::Bounds::FromMinMax(ToVector3(min), ToVector3(max));
		}

		// Creates a bounding box that encapsulates both given bounds.
		static Bounds4 Combine(const Bounds4& a, const Bounds4& b)
		{
			return { Min(a.min, b.min), Max(a.max, b.max) };
		}

		// Grows to encapsulate other bounds.
		void Encapsulate(const Bounds4& other)
		{
			min = Min(min, other.min);
			max = Max(max, other.max);
		}

		// Grows to encapsulate a point.
		void Encapsulate(const Float4 point)
		{
			min = Min(min, point);
			max = Max(max, point);
		}

		// Grows every side by 'amount' (a radius, thickness or margin).
		void Expand(const float amount)
		{
			const Float4 a = Splat(amount);
			min = min - a;
			max = max + a;
		}

		Float4 Center() const
		{
			return (min + max) * 0.5f;
		}

		Float4 HalfExtents() const
		{
			return (max - min) * 0.5f;
		}

		// Is the point inside the bounds? Points on the surface count as inside.
		bool Contains(const Float4 point) const
		{
			return AllXYZ(And(LessEqual(min, point), LessEqual(point, max)));
		}

		// Are the other bounds completely inside these? Bounds that touch from inside count as inside.
		bool Contains(const Bounds4& other) const
		{
			return AllXYZ(And(LessEqual(min, other.min), LessEqual(other.max, max)));
		}

		// Do the bounds overlap? Touching bounds count as overlapping.
		bool Overlaps(const Bounds4& other) const
		{
			return !AnyXYZ(Or(Greater(min, other.max), Greater(other.min, max)));
		}

		// dx·dy + dy·dz + dz·dx: half the surface area, enough for the SAH, which only compares ratios.
		// Empty or inverted bounds give 0.
		float HalfSurfaceArea() const
		{
			const Float4 d = Max(max - min, Zero());
			return Dot3(d, Swizzle<1, 2, 0, 3>(d));
		}

		float SurfaceArea() const
		{
			return 2.0f * HalfSurfaceArea();
		}
	};
}