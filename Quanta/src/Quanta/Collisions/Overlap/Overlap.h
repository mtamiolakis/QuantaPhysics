#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Shapes/Sphere.h>
#include <Quanta/Shapes/Box.h>
#include <Quanta/Shapes/Capsule.h>
#include <Quanta/Shapes/TriangleMesh.h>

#include <Quanta/Math/Geometry.h>

#include <cassert>
#include <type_traits>

namespace Quanta
{
	template <typename A, typename B, bool (*TestOverlap)(const A&, const Math::Pose&, const B&, const Math::Pose&)>
	inline bool OverlapTestShapes(const ShapeCollection& shapes, ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB)
	{
		return TestOverlap(shapes.Get<A>(a), poseA, shapes.Get<B>(b), poseB);
	}

	// --- Overlap Tests ---

	inline bool TestOverlap(const Sphere& a, const Math::Pose& poseA, const Sphere& b, const Math::Pose& poseB)
	{
		return Math::SphereOverlapsSphere(poseA.position, a.radius, poseB.position, b.radius);
	}

	inline bool TestOverlap(const Sphere& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB)
	{
		return Math::SphereOverlapsBox(poseA.position, a.radius, poseB, b.halfExtents);
	}

	inline bool TestOverlap(const Sphere& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB)
	{
		// Convert capsule ends to world space.
		const Math::Vector3 segA = poseB.LocalToWorld(Math::Vector3(0.0f, -b.halfHeight, 0.0f));
		const Math::Vector3 segB = poseB.LocalToWorld(Math::Vector3(0.0f, b.halfHeight, 0.0f));

		return Math::SphereOverlapsCapsule(poseA.position, a.radius, segA, segB, b.radius);
	}

	inline bool TestOverlap(const Box& a, const Math::Pose& poseA, const Box& b, const Math::Pose& poseB)
	{
		return Math::BoxOverlapsBox(poseA, a.halfExtents, poseB, b.halfExtents);
	}

	inline bool TestOverlap(const Box& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB)
	{
		// Convert capsule ends to world space.
		const Math::Vector3 segA = poseB.LocalToWorld(Math::Vector3(0.0f, -b.halfHeight, 0.0f));
		const Math::Vector3 segB = poseB.LocalToWorld(Math::Vector3(0.0f, b.halfHeight, 0.0f));

		return Math::BoxOverlapsCapsule(poseA, a.halfExtents, segA, segB, b.radius);
	}

	inline bool TestOverlap(const Capsule& a, const Math::Pose& poseA, const Capsule& b, const Math::Pose& poseB)
	{
		// Convert capsule ends to world space.
		const Math::Vector3 capASegA = poseA.LocalToWorld(Math::Vector3(0.0f, -a.halfHeight, 0.0f));
		const Math::Vector3 capASegB = poseA.LocalToWorld(Math::Vector3(0.0f, a.halfHeight, 0.0f));
		const Math::Vector3 capBSegA = poseB.LocalToWorld(Math::Vector3(0.0f, -b.halfHeight, 0.0f));
		const Math::Vector3 capBSegB = poseB.LocalToWorld(Math::Vector3(0.0f, b.halfHeight, 0.0f));

		return Math::CapsuleOverlapsCapsule(capASegA, capASegB, a.radius, capBSegA, capBSegB, b.radius);
	}

	// ----- Shapes vs Softbody Particles -----

	// Sphere vs Particle
	inline bool TestOverlap(const Sphere& shape, const Math::Pose& shapePose, const Math::Vector3& particlePos, float particleRadius)
	{
		return (shapePose.position - particlePos).LengthSqr() <= (shape.radius + particleRadius) * (shape.radius + particleRadius);
	}

	// Box vs Particle
	inline bool TestOverlap(const Box& shape, const Math::Pose& shapePose, const Math::Vector3& particlePos, float particleRadius)
	{
		const Math::Vector3& localPos = shapePose.WorldToLocal(particlePos);

		const Math::Vector3& boxMin = -shape.halfExtents - Math::Vector3::FromNumber(particleRadius);
		const Math::Vector3& boxMax = shape.halfExtents + Math::Vector3::FromNumber(particleRadius);

		return boxMin <= localPos && boxMax >= localPos;
	}

	// Capsule vs Particle
	inline bool TestOverlap(const Capsule& shape, const Math::Pose& shapePose, const Math::Vector3& particlePos, float particleRadius)
	{
		// Convert capsule ends to world space.
		const Math::Vector3 segA = shapePose.LocalToWorld(Math::Vector3(0.0f, -shape.halfHeight, 0.0f));
		const Math::Vector3 segB = shapePose.LocalToWorld(Math::Vector3(0.0f, shape.halfHeight, 0.0f));

		const Math::Vector3& closestPt = Math::ClosestPointOnLineSegment(particlePos, segA, segB);

		return (closestPt - particlePos).LengthSqr() <= (shape.radius + particleRadius) * (shape.radius + particleRadius);
	}

	// ----- Shapes vs Softbody Triangles -----

	// Sphere vs Triangle
	inline bool TestOverlap(const Sphere& shape, const Math::Pose& shapePose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, float thickness)
	{
		Math::Vector3 bar;
		const Math::Vector3 onTriangle = Math::ClosestPointOnTriangle(shapePose.position, a, b, c, bar);

		const float reach = shape.radius + thickness;
		return (shapePose.position - onTriangle).LengthSqr() <= reach * reach;
	}

	// Box vs Triangle
	inline bool TestOverlap(const Box& shape, const Math::Pose& shapePose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, float thickness)
	{
		// From Real-Time Collision Detection, Christer Ericson, 5.2.9
		// Separating axis test in the box's frame, where the box is axis-aligned and centred at the origin. 13 axes:
		// the box's 3 face normals, the triangle's normal, and the 9 cross products of their edges.
		// The thickness is added to the box's projection on every axis: exact on the face axes,
		// slightly generous at the box's edges and corners (never misses a real overlap).
		using Math::Vector3;

		const Vector3& e = shape.halfExtents;

		// The triangle in the box's frame.
		const Vector3 v0 = shapePose.WorldToLocal(a);
		const Vector3 v1 = shapePose.WorldToLocal(b);
		const Vector3 v2 = shapePose.WorldToLocal(c);

		// The box's face normals: compare the triangle's extent with the box grown by the thickness.
		for (int i = 0; i < 3; i++)
		{
			const float r = e[i] + thickness;
			if (std::max({ v0[i], v1[i], v2[i] }) < -r || std::min({ v0[i], v1[i], v2[i] }) > r)
				return false;
		}

		const Vector3 edges[3] = { v1 - v0, v2 - v1, v0 - v2 };

		// The triangle's normal: the box's centre (the origin) against the triangle's plane.
		{
			const Vector3 n = Vector3::Cross(edges[0], edges[1]);
			const float nLength = n.Length();
			if (nLength > 1e-12f)   // skip for a degenerate (zero-area) triangle: the other axes still cover it
			{
				const float r = e.x * std::abs(n.x) + e.y * std::abs(n.y) + e.z * std::abs(n.z) + thickness * nLength;
				if (std::abs(Vector3::Dot(n, v0)) > r)
					return false;
			}
		}

		// The 9 cross products of a box axis with a triangle edge.
		const Vector3 boxAxes[3] = { Vector3(1.0f, 0.0f, 0.0f), Vector3(0.0f, 1.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f) };
		for (int i = 0; i < 3; i++)
		{
			for (int j = 0; j < 3; j++)
			{
				const Vector3 axis = Vector3::Cross(boxAxes[i], edges[j]);
				const float axisLengthSqr = axis.LengthSqr();
				if (axisLengthSqr < 1e-12f)   // edge parallel to this box axis: no new direction to test
					continue;

				const float p0 = Vector3::Dot(v0, axis);
				const float p1 = Vector3::Dot(v1, axis);
				const float p2 = Vector3::Dot(v2, axis);

				const float r = e.x * std::abs(axis.x) + e.y * std::abs(axis.y) + e.z * std::abs(axis.z) + thickness * std::sqrt(axisLengthSqr);
				if (std::max({ p0, p1, p2 }) < -r || std::min({ p0, p1, p2 }) > r)
					return false;
			}
		}

		// No separating axis: the box (grown by the thickness) touches the triangle.
		return true;
	}

	// Capsule vs Triangle
	inline bool TestOverlap(const Capsule& shape, const Math::Pose& shapePose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, float thickness)
	{
		// The point of the capsule's segment closest to the triangle, then the same as a sphere there.
		const Math::Vector3 half = shapePose.rotation.Rotate(Math::Vector3(0.0f, shape.halfHeight, 0.0f));
		const Math::Vector3 onSegment = ClosestPointOfSegmentToTriangle(shapePose.position - half, shapePose.position + half, a, b, c);

		Math::Vector3 bar;
		const Math::Vector3 onTriangle = Math::ClosestPointOnTriangle(onSegment, a, b, c, bar);

		const float reach = shape.radius + thickness;
		return (onTriangle - onSegment).LengthSqr() <= reach * reach;
	}

	// Calls the test for two concrete shapes in the order it exists: lower shape type first.
	// The order is known at compile time, and overlap is symmetric, so swapping needs no fix-up.
	template <typename A, typename B>
	inline bool TestOverlapAnyOrder(const A& a, const Math::Pose& poseA, const B& b, const Math::Pose& poseB)
	{
		if constexpr (A::Type <= B::Type)
			return TestOverlap(a, poseA, b, poseB);
		else
			return TestOverlap(b, poseB, a, poseA);
	}

	// ---- Shape vs Non-Convex Shape ----
	template <typename T>
	inline bool TestOverlap(const T& shape, const Math::Pose& shapePose, const TriangleMesh& mesh, const Math::Pose& meshPose)
	{
		const Math::Pose localPose = meshPose.WorldToLocal(shapePose);
		const Math::Bounds localBounds = shape.ComputeBounds(localPose);

		bool hit = false;
		mesh.QueryTriangles(localBounds, [&](uint32_t t)
			{
				Math::Vector3 a, b, c;
				mesh.GetTriangle(t, a, b, c);

				hit = TestOverlap(shape, localPose, a, b, c, 0.0f);
				return !hit;   // Stop at the first
			});

		return hit;
	}

	// The signature every entry of the table has: shapes given by handle.
	using OverlapFunction = bool (*)(const ShapeCollection& shapes,
		ShapeHandle a, const Math::Pose& poseA,
		ShapeHandle b, const Math::Pose& poseB);

	// The test for every pair of shape types, indexed by [type of A][type of B].
	// Only filled where A's type comes before or is the same as B's.
	constexpr OverlapFunction overlapTestTable[(int)ShapeType::Count][(int)ShapeType::Count] =
	{
		//              Sphere											Box																Capsule
		/* Sphere  */ { OverlapTestShapes<Sphere, Sphere,TestOverlap>,	OverlapTestShapes<Sphere, Box, TestOverlap>,					OverlapTestShapes<Sphere, Capsule, TestOverlap>	},
		/* Box     */ { nullptr,										OverlapTestShapes<Box, Box, TestOverlap>,						OverlapTestShapes<Box, Capsule, TestOverlap>		},
		/* Capsule */ { nullptr,										nullptr,														OverlapTestShapes<Capsule, Capsule, TestOverlap>	},
	};

	// Shape overlaps shape (both registered in the collection)
	inline bool Overlap(ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, const ShapeCollection& shapes)
	{
		const int typeA = a.GetShapeTypeIndex();
		const int typeB = b.GetShapeTypeIndex();

		// The table only has the tests where A's type comes first.
		if (typeA <= typeB)
			return overlapTestTable[typeA][typeB](shapes, a, poseA, b, poseB);

		// Otherwise test the pair the other way round.
		return overlapTestTable[typeB][typeA](shapes, b, poseB, a, poseA);
	}

	// Unregistered shape (not in the collection) overlaps a registered shape.
	template <typename T>
	inline bool Overlap(const T& a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, const ShapeCollection& shapes)
	{
		switch (b.GetShapeType())
		{
		case ShapeType::Sphere:  return TestOverlapAnyOrder(a, poseA, shapes.Get<Sphere>(b), poseB);
		case ShapeType::Box:     return TestOverlapAnyOrder(a, poseA, shapes.Get<Box>(b), poseB);
		case ShapeType::Capsule: return TestOverlapAnyOrder(a, poseA, shapes.Get<Capsule>(b), poseB);
		case ShapeType::TriangleMesh: return TestOverlap(a, poseA, shapes.Get<TriangleMesh>(b), poseB);
		default: assert(false); return false;
		}
	}

	// Shape overlaps particle (point w/ radius).
	inline bool Overlap(ShapeHandle shape, const Math::Pose& pose, const Math::Vector3& p, float radius, const ShapeCollection& shapes)
	{
		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:  return TestOverlap(shapes.Get<Sphere>(shape), pose, p, radius);
		case ShapeType::Box:     return TestOverlap(shapes.Get<Box>(shape), pose, p, radius);
		case ShapeType::Capsule: return TestOverlap(shapes.Get<Capsule>(shape), pose, p, radius);
		default: return false;
		}
	}

	// Shape overlaps triangle (w/ thickness).
	inline bool Overlap(ShapeHandle shape, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, float thickness, const ShapeCollection& shapes)
	{
		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:  return TestOverlap(shapes.Get<Sphere>(shape), pose, a, b, c, thickness);
		case ShapeType::Box:     return TestOverlap(shapes.Get<Box>(shape), pose, a, b, c, thickness);
		case ShapeType::Capsule: return TestOverlap(shapes.Get<Capsule>(shape), pose, a, b, c, thickness);
		default: return false;
		}
	}

	// ----- Shapes vs Dynamic shapes -----

	// The points of a dynamic shape whose spheres overlap a rigid shape. f(point) for each: return false to stop.
	// Returns whether any did.
	template <typename T, typename Dynamic, typename F>
	inline bool OverlapPoints(const T& shape, const Math::Pose& pose, const Dynamic& dynamic, F&& f)
	{
		const float radius = dynamic.GetRadius();

		Math::Bounds query = shape.ComputeBounds(pose);
		query.min -= radius;
		query.max += radius;

		if (!query.Overlaps(dynamic.GetBounds()))
			return false;

		bool any = false;
		dynamic.ForEachCandidatePoint(query, [&](uint32_t point)
			{
				const Math::Vector3& p = dynamic.PointPosition(point);
				if (!query.Contains(p) || !TestOverlap(shape, pose, p, radius))
					return true;

				any = true;
				return f(point);
			});

		return any;
	}

	// A rigid shape against a dynamic shape's triangles (with their thickness).
	template <typename T, typename Dynamic>
	inline bool OverlapTriangles(const T& shape, const Math::Pose& pose, const Dynamic& dynamic)
	{
		const float thickness = dynamic.GetRadius();

		Math::Bounds query = shape.ComputeBounds(pose);
		query.min -= thickness;
		query.max += thickness;

		if (!query.Overlaps(dynamic.GetBounds()))
			return false;

		bool overlaps = false;
		dynamic.QueryTriangles(query, [&](uint32_t t)
			{
				uint32_t v0, v1, v2;
				dynamic.TriangleCorners(t, v0, v1, v2);

				if (TestOverlap(shape, pose, dynamic.PointPosition(v0), dynamic.PointPosition(v1), dynamic.PointPosition(v2), thickness))
				{
					overlaps = true;
					return false;   // The first one is enough
				}
				return true;
			});

		return overlaps;
	}

	// A rigid shape against a dynamic shape.
	template <typename T>
	inline bool OverlapDynamic(const T& shape, const Math::Pose& pose, ShapeHandle dynamicShape, const ShapeCollection& shapes)
	{
		bool overlaps = false;
		shapes.VisitDynamic(dynamicShape, [&](const auto& dynamic)
			{
				using Dynamic = std::decay_t<decltype(dynamic)>;

				if constexpr (Dynamic::kHasTriangles)
					overlaps = OverlapTriangles(shape, pose, dynamic);
				else if constexpr (Dynamic::kHasPoints)
					overlaps = OverlapPoints(shape, pose, dynamic, [](uint32_t) { return false; });
				else
					static_assert(sizeof(Dynamic) == 0, "No overlap test for this dynamic shape yet");
			});

		return overlaps;
	}

}