#pragma once

#include <Quanta/Collisions/Distance/Shapecast.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Shapes/ShapeCollection.h>

namespace Quanta
{
	// One shape cast against one collider.
	struct ShapecastHit
	{
		float fraction = 0.0f;          // Along the translation
		Math::Vector3 point;            // World, on the collider's surface
		Math::Vector3 normal;           // World, unit, out of the collider towards the cast shape
		float depth = 0.0f;             // How far inside the collider the shape started, if it did
		bool startedOverlapping = false;
		int index = -1;                                      // Mesh, height field and softbody hits: the triangle, segment or particle
		Math::Vector3 barycentric = Math::Vector3::Zero();   // Triangle and segment hits: the corners' weights at the point
	};

	namespace ShapecastDetail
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
			const Math::Vector3& translation, ShapecastHit& out)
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
	
		template <typename T, typename NonConvexShape>
		bool CastNonConvexMesh(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
			const NonConvexShape& mesh, const Math::Pose& meshPose, ShapecastHit& out)
		{
			using Math::Vector3;

			// Meshes are only moved and turned, so fractions are the same in their space.
			const Math::Pose localStart = meshPose.WorldToLocal(start);
			const Vector3 localTranslation = meshPose.DirectionWorldToLocal(translation);
			const float length = localTranslation.Length();
			const Vector3 direction = length > 1e-12f ? localTranslation / length : Vector3(0.0f, 1.0f, 0.0f);
			const ShapeProxy proxy = MakeProxy(shape);

			bool hit = false;
			float best = maxFraction;

			mesh.SweepTriangles(shape.ComputeBounds(localStart), direction, maxFraction * length, [&](uint32_t t, float& maxT)
				{
					if (!mesh.HasTriangle(t))
						return;

					Vector3 v[3];
					mesh.GetTriangle(t, v[0], v[1], v[2]);
					const Vector3 n = mesh.TriangleNormal(t);

					// One-sided: a shape that starts behind the triangle passes through it.
					if (Vector3::Dot(localStart.position - v[0], n) < 0.0f)
						return;

					const CastOutput cast = Shapecast(ShapeProxy::FromInline(v, 3, 0.0f), Math::Pose::Identity(), proxy, localStart, localTranslation, best);
					if (!cast.hit)
						return;

					ShapecastHit candidate;
					candidate.fraction = cast.fraction;
					candidate.point = cast.point;
					candidate.normal = cast.normal;
					candidate.startedOverlapping = cast.startedOverlapping;
					candidate.index = (int)t;
					Math::ClosestPointOnTriangle(candidate.point, v[0], v[1], v[2], candidate.barycentric);   // The corners' weights at the hit point

					if (cast.startedOverlapping)
					{
						// The narrow phase's mesh test knows the normal and depth.
						ContactManifold manifold;
						if (TestMeshTriangle(v[0], v[1], v[2], n, shape, localStart, 0.0f, manifold) && manifold.pointCount > 0)
						{
							int deepest = 0;
							for (int i = 1; i < manifold.pointCount; i++)
								if (manifold.points[i].depth > manifold.points[deepest].depth)
									deepest = i;

							candidate.normal = manifold.normal;
							candidate.point = manifold.points[deepest].point;
							candidate.depth = manifold.points[deepest].depth;
							Math::ClosestPointOnTriangle(candidate.point, v[0], v[1], v[2], candidate.barycentric);
						}
						else
						{
							candidate.normal = n;
						}
					}
					else
					{
						// On an inactive edge or corner: push along the face, as the contacts do.
						if (!mesh.IsFeatureActive(t, TriangleFeature::FromBarycentric(candidate.barycentric)))
							candidate.normal = n;
					}

					// The earliest hit, among start overlaps, the deepest.
					const bool earlier = !hit || candidate.fraction < out.fraction;
					const bool deeper = hit && candidate.startedOverlapping && out.startedOverlapping && candidate.depth > out.depth;
					if (earlier || deeper)
					{
						out = candidate;
						hit = true;
						best = candidate.fraction;
						maxT = best * length;
					}
				});

			if (!hit)
				return false;

			// Back to world space.
			out.point = meshPose.LocalToWorld(out.point);
			out.normal = meshPose.DirectionLocalToWorld(out.normal);
			return true;
		}
	
		template <typename T, typename DynamicShape>
		bool CastDynamicShape(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
			const DynamicShape& soft, ShapecastHit& out)
		{
			using Math::Vector3;

			const float length = translation.Length();
			const Vector3 direction = length > 1e-12f ? translation / length : Vector3(0.0f, 1.0f, 0.0f);
			const ShapeProxy proxy = MakeProxy(shape);

			bool hit = false;
			float best = maxFraction;

			soft.SweepElements(shape.ComputeBounds(start), direction, maxFraction * length, [&](uint32_t element, float& maxT)
				{
					const CastOutput cast = Shapecast(soft.ElementProxy(element), Math::Pose::Identity(), proxy, start, translation, best);
					if (!cast.hit || (hit && cast.fraction >= out.fraction))
						return;

					out.fraction = cast.fraction;
					out.point = cast.point;
					out.normal = cast.normal;
					out.depth = 0.0f;
					out.startedOverlapping = cast.startedOverlapping;
					soft.ElementHit(element, cast.point, out.index, out.barycentric);

					if (cast.startedOverlapping)
						out.normal = -direction;

					hit = true;
					best = cast.fraction;
					maxT = best * length;
				});

			return hit;
		}
}

	// Casts a primitive shape from 'start' along 'translation' (world, up to maxFraction of it) against one convex collider.
	// Returns false if it misses.
	template <typename T>
	bool CastConvex(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
		ShapeHandle target, const Math::Pose& targetPose, const ShapeCollection& shapes, ShapecastHit& out)
	{
		bool hit = false;

		shapes.VisitConvex(target, [&](const auto& targetShape)
			{
				const CastOutput cast = Shapecast(MakeProxy(targetShape), targetPose, MakeProxy(shape), start, translation, maxFraction);
				if (!cast.hit)
					return;

				hit = true;
				out.fraction = cast.fraction;
				out.point = cast.point;
				out.normal = cast.normal;
				out.depth = 0.0f;
				out.startedOverlapping = cast.startedOverlapping;

				if (cast.startedOverlapping)
					ShapecastDetail::FillStartOverlap(targetShape, targetPose, shape, start, translation, out);
			});

		return hit;
	}

	// Casts a primitive shape against a non-convex shape (TriangleMesh, HeightField), in its space.
	// Returns false if it misses.
	template <typename T>
	bool CastNonConvex(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
		ShapeHandle target, const Math::Pose& targetPose, const ShapeCollection& shapes, ShapecastHit& out)
	{
		bool hit = false;

		shapes.VisitNonConvex(target, [&](const auto& mesh)
			{
				hit = ShapecastDetail::CastNonConvexMesh(shape, start, translation, maxFraction, mesh, targetPose, out);
			});

		return hit;
	}

	// Casts a primitive shape against a dynamic collision shape (softbody collider), in world space.
	// Returns false if it misses.
	template <typename T>
	bool CastDynamic(const T& shape, const Math::Pose& start, const Math::Vector3& translation, float maxFraction,
		ShapeHandle target, const ShapeCollection& shapes, ShapecastHit& out)
	{
		bool hit = false;

		shapes.VisitDynamic(target, [&](const auto& soft)
			{
				hit = ShapecastDetail::CastDynamicShape(shape, start, translation, maxFraction, soft, out);
			});

		return hit;
	}
}