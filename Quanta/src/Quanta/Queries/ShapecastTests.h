#pragma once

#include <Quanta/Collisions/Distance/ShapeCast.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Shapes/ShapeCollection.h>

namespace Quanta
{
	// One shape cast against one collider.
	struct ShapeCastHit
	{
		float fraction = 0.0f;          // Along the translation
		Math::Vector3 point;            // World, on the collider's surface
		Math::Vector3 normal;           // World, unit, out of the collider towards the cast shape
		float depth = 0.0f;             // How far inside the collider the shape started, if it did
		bool startedOverlapping = false;
	};

	namespace ShapeCastDetail
	{
		// The contact manifold of two concretely typed convex shapes, with the normal from A towards B, whatever their order.
		// The narrow phase's tests take the lower shape type first, so a reversed pair runs the other way and turns the normal.
		template <typename A, typename B>
		bool CollidePair(const A& a, const Math::Pose& poseA, const B& b, const Math::Pose& poseB, ContactManifold& out)
		{
			out.pointCount = 0;

			if constexpr ((int)A::Type <= (int)B::Type)
			{
				return Test(a, poseA, b, poseB, 0.0f, out);
			}
			else
			{
				const bool touching = Test(b, poseB, a, poseA, 0.0f, out);
				out.normal = -out.normal;
				return touching;
			}
		}

		// The normal and depth of a cast shape that starts inside a collider: the narrow phase knows, GJK doesn't.
		template <typename Target, typename T>
		void FillStartOverlap(const Target& target, const Math::Pose& targetPose, const T& shape, const Math::Pose& start,
			const Math::Vector3& translation, ShapeCastHit& out)
		{
			ContactManifold manifold;
			if (CollidePair(target, targetPose, shape, start, manifold) && manifold.pointCount > 0)
			{
				int deepest = 0;
				for (int i = 1; i < manifold.pointCount; i++)
					if (manifold.points[i].depth > manifold.points[deepest].depth)
						deepest = i;

				out.normal = manifold.normal;
				out.point = manifold.points[deepest].point;
				out.depth = manifold.points[deepest].depth;
				return;
			}

			// Very unlikely: GJK saw the cores meet but the test found nothing. Back out the way it came.
			const float length = translation.Length();
			out.normal = length > 1e-12f ? -translation / length : Math::Vector3(0.0f, 1.0f, 0.0f);
			out.depth = 0.0f;
		}
	}

	// Casts a sphere, capsule or box from 'start' along 'translation' (world, up to maxFraction of it) against one convex collider.
	// False if it misses.
	template <typename T>
	bool CastConvex(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
		ShapeHandle target, const Math::Pose& targetPose, const ShapeCollection& shapes, ShapeCastHit& out)
	{
		bool hit = false;

		shapes.VisitConvex(target, [&](const auto& targetShape)
			{
				const CastOutput cast = ShapeCast(MakeProxy(targetShape), targetPose, MakeProxy(shape), start, translation, maxFraction);
				if (!cast.hit)
					return;

				hit = true;
				out.fraction = cast.fraction;
				out.point = cast.point;
				out.normal = cast.normal;
				out.depth = 0.0f;
				out.startedOverlapping = cast.startedOverlapping;

				if (cast.startedOverlapping)
					ShapeCastDetail::FillStartOverlap(targetShape, targetPose, shape, start, translation, out);
			});

		return hit;
	}
}