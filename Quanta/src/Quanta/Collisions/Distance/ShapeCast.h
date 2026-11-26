#pragma once

#include <Quanta/Collisions/Distance/Gjk.h>
#include <Quanta/Collisions/Distance/ShapeProxy.h>
#include <Quanta/Math/Math.h>

#include <algorithm>

namespace Quanta
{
	// Where a shape cast stopped.
	struct CastOutput
	{
		Math::Vector3 point;            // World, on A's surface (the shape that was hit)
		Math::Vector3 normal;           // World, unit, out of A towards B. Zero when B started overlapping A
		float fraction = 0.0f;          // Along the translation: B stopped at its start + fraction * translation
		int iterations = 0;
		bool hit = false;
		bool startedOverlapping = false;   // B's core was already inside A's at the start: the caller finds the normal and depth
	};

	namespace Cast
	{
		constexpr int kMaxIterations = 20;
		constexpr float kSlop = 0.005f;                 // 5 mm: how far short of touching shapes without a radius stop
		constexpr float kTolerance = 0.25f * kSlop;     // Within this of the target distance counts as arrived
	}

	// Sweeps B along 'translation' (world) from poseB, without turning, against A at poseA, up to maxFraction of the translation.
	// Conservative advancement: step by how far B can surely move before touching, from the GJK distance, until it's close enough.
	// Shapes with radii stop touching; shapes without stop kSlop apart, since GJK can't measure point sets touching.
	inline CastOutput ShapeCast(const ShapeProxy& a, const Math::Pose& poseA, const ShapeProxy& b, const Math::Pose& poseB,
		const Math::Vector3& translation, float maxFraction = 1.0f)
	{
		using Math::Vector3;
		using namespace Cast;

		CastOutput out;

		// The core distance to stop at.
		const float totalRadius = a.radius + b.radius;
		const float target = std::max(kSlop, totalRadius);

		Math::Pose moved = poseB;
		float fraction = 0.0f;

		for (int iteration = 0; iteration < kMaxIterations; iteration++)
		{
			moved.position = poseB.position + fraction * translation;
			const DistanceOutput d = ShapeDistance(a, poseA, b, moved);
			out.iterations = iteration + 1;

			// Cores overlapping: only possible at the start, since every step stops short of the target.
			if (d.coresOverlap)
			{
				out.hit = true;
				out.startedOverlapping = iteration == 0;
				out.fraction = fraction;
				out.point = d.pointA;
				out.normal = Vector3::Zero();
				return out;
			}

			// How fast B closes in on A along the translation, at the closest points.
			const float approach = -Vector3::Dot(translation, d.normal);
			const float coreDistance = d.distance + totalRadius;

			if (coreDistance < target + kTolerance)
			{
				// Touching at the start but moving away or along A: not a hit, so B can slide along what it rests on.
				if (iteration == 0 && approach <= 0.0f)
					return out;

				out.hit = true;
				out.fraction = fraction;
				out.point = d.pointA;
				out.normal = d.normal;
				return out;
			}

			// Not closing in: under pure translation the distance between convex shapes never shrinks again.
			if (approach <= 0.0f)
				return out;

			// As far as B can surely move without coming closer than the target.
			fraction += (coreDistance - target) / approach;
			if (fraction >= maxFraction)
				return out;
		}

		// Out of iterations: treated as a miss.
		return out;
	}
}