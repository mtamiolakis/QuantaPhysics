#pragma once
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

// Tests Shape vs Shape
#include <Quanta/Collisions/NarrowPhase/Tests/SphereSphere.h>
#include <Quanta/Collisions/NarrowPhase/Tests/SphereCapsule.h>
#include <Quanta/Collisions/NarrowPhase/Tests/SphereBox.h>
#include <Quanta/Collisions/NarrowPhase/Tests/SphereConvexHull.h>
#include <Quanta/Collisions/NarrowPhase/Tests/CapsuleCapsule.h>
#include <Quanta/Collisions/NarrowPhase/Tests/CapsuleConvexHull.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxCapsule.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxBox.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxConvexHull.h>
#include <Quanta/Collisions/NarrowPhase/Tests/ConvexHullConvexHull.h>

// Tests Shape vs Non-Convex Shape
#include <Quanta/Collisions/NarrowPhase/Tests/SphereMeshTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/CapsuleMeshTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxMeshTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/ConvexHullMeshTriangle.h>

// Tests Dynamic Shape vs Non-Convex Shape
#include <Quanta/Collisions/NarrowPhase/Tests/ParticleMeshTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/MeshEdgeTriangle.h>

// Tests Shape vs Point
#include <Quanta/Collisions/NarrowPhase/Tests/SpherePoint.h>
#include <Quanta/Collisions/NarrowPhase/Tests/CapsulePoint.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxPoint.h>
#include <Quanta/Collisions/NarrowPhase/Tests/ConvexHullPoint.h>

// Tests Shape vs Dynamic Shape Triangle
#include <Quanta/Collisions/NarrowPhase/Tests/SphereTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/CapsuleTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/BoxTriangle.h>
#include <Quanta/Collisions/NarrowPhase/Tests/ConvexHullTriangle.h>

// Tests Particle vs Dynamic Shape Triangle
#include <Quanta/Collisions/NarrowPhase/Tests/ParticleTriangle.h>

namespace Quanta
{
	// Turns a test written for two concrete shape types into the table's signature:
	// it looks up the two shapes, then calls the test.
	template <typename A, typename B, bool (*Test)(const A&, const Math::Pose&, const B&, const Math::Pose&, float, ContactManifold&)>
	inline bool TestShapes(const ShapeCollection& shapes, ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		return Test(shapes.Get<A>(a), poseA, shapes.Get<B>(b), poseB, margin, out);
	}

	// The signature every entry of the table has: shapes given by handle.
	using CollideFunction = bool (*)(const ShapeCollection& shapes,
		ShapeHandle a, const Math::Pose& poseA,
		ShapeHandle b, const Math::Pose& poseB,
		float margin,
		ContactManifold& out);

	// The test for every pair of shape types, indexed by [type of A][type of B].
	// Only filled where A's type comes before or is the same as B's: Collide() swaps the other pairs.
	// nullptr: no test written yet.
	constexpr CollideFunction collideTable[(int)ShapeType::Count][(int)ShapeType::Count] =
	{
		//              Sphere									Box								Capsule								 ConvexHull
		/* Sphere		*/ { TestShapes<Sphere, Sphere, Test>,	TestShapes<Sphere, Box, Test>,	TestShapes<Sphere, Capsule, Test>,	 TestShapes<Sphere, ConvexHull, Test>		},
		/* Box			*/ { nullptr,							TestShapes<Box, Box, Test>,		TestShapes<Box, Capsule, Test>,		 TestShapes<Box, ConvexHull, Test>			},
		/* Capsule		*/ { nullptr,							nullptr,						TestShapes<Capsule, Capsule, Test>,	 TestShapes<Capsule, ConvexHull, Test>		},
		/* ConvexHull	*/ { nullptr,							nullptr,						nullptr,							 TestShapes<ConvexHull, ConvexHull, Test>	}
	};

	// Tests two shapes. Outputs the manifold's normal points from A towards B.
	inline bool Collide(const ShapeCollection& shapes, ShapeHandle a, const Math::Pose& poseA, ShapeHandle b, const Math::Pose& poseB, float margin, ContactManifold& out)
	{
		const int typeA = a.GetShapeTypeIndex();
		const int typeB = b.GetShapeTypeIndex();

		out.pointCount = 0;

		// The table only has the tests where A's type comes first.
		if (typeA <= typeB)
			return collideTable[typeA][typeB](shapes, a, poseA, b, poseB, margin, out);

		// Otherwise test the pair the other way round, and turn the normal back.
		const bool touching = collideTable[typeB][typeA](shapes, b, poseB, a, poseA, margin, out);

		out.normal = -out.normal;

		return touching;
	}

	// Tests a shape vs a Mesh's triangle
	inline bool CollideMeshTriangle(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& pose,
		const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& faceNormal, float margin, ContactManifold& out)
	{
		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:  
			return TestMeshTriangle(a, b, c, faceNormal, shapes.Get<Sphere>(shape), pose, margin, out);
		case ShapeType::Capsule: 
			return TestMeshTriangle(a, b, c, faceNormal, shapes.Get<Capsule>(shape), pose, margin, out);
		case ShapeType::Box:     
			return TestMeshTriangle(a, b, c, faceNormal, shapes.Get<Box>(shape), pose, margin, out);
		case ShapeType::ConvexHull:
			return TestMeshTriangle(a, b, c, faceNormal, shapes.Get<ConvexHull>(shape), pose, margin, out);
		default:                return false;   // TODO: Capsule & Box
		}
	}

	// Tests a shape vs particle (point w/ radius). Outputs the contact point
	inline bool Collide(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& pose, const Math::Vector3& p, float radius, float margin, ContactPoint& out)
	{
		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:  return Test(shapes.Get<Sphere>(shape), pose, p, radius, margin, out);
		case ShapeType::Box:     return Test(shapes.Get<Box>(shape), pose, p, radius, margin, out);
		case ShapeType::Capsule: return Test(shapes.Get<Capsule>(shape), pose, p, radius, margin, out);
		case ShapeType::ConvexHull: return Test(shapes.Get<ConvexHull>(shape), pose, p, radius, margin, out);
		default: return false;
		}
	}

	// Tests a shape against a capsule given by value: a segment of a dynamic shape. The normal points from the shape towards the capsule.
	inline bool CollideCapsule(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& pose,
		const Capsule& capsule, const Math::Pose& capsulePose, float margin, ContactManifold& out)
	{
		out.pointCount = 0;

		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:  return Test(shapes.Get<Sphere>(shape), pose, capsule, capsulePose, margin, out);
		case ShapeType::Box:     return Test(shapes.Get<Box>(shape), pose, capsule, capsulePose, margin, out);
		case ShapeType::Capsule: return Test(shapes.Get<Capsule>(shape), pose, capsule, capsulePose, margin, out);
		case ShapeType::ConvexHull:
		{
			// The capsule-hull test's normal points from the capsule: turn it to point from the hull.
			const bool touching = Test(capsule, capsulePose, shapes.Get<ConvexHull>(shape), pose, margin, out);
			out.normal = -out.normal;
			return touching;
		}
		default: return false;
		}
	}

	// Tests a shape vs triangle. Outputs the triangle contact manifold
	inline bool Collide(const ShapeCollection& shapes, ShapeHandle shape, const Math::Pose& pose, const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c,
		const Math::Vector3& outward, float thickness, float margin, TriangleContactManifold& out)
	{
		switch (shape.GetShapeType())
		{
		case ShapeType::Sphere:		return Test(shapes.Get<Sphere>(shape), pose, a, b, c, outward, thickness, margin, out);
		case ShapeType::Capsule:    return Test(shapes.Get<Capsule>(shape), pose, a, b, c, outward, thickness, margin, out);
		case ShapeType::Box:		return Test(shapes.Get<Box>(shape), pose, a, b, c, outward, thickness, margin, out);
		case ShapeType::ConvexHull:	return Test(shapes.Get<ConvexHull>(shape), pose, a, b, c, outward, thickness, margin, out);
		default: return false;
		}
	}

	// Tests a particle from a softbody against a triangle of another softbody.
	inline bool Collide(const Math::Vector3& p, const Math::Vector3& pPrevious,
		const Math::Vector3& a, const Math::Vector3& b, const Math::Vector3& c, const Math::Vector3& outward,
		const Math::Vector3& aPrevious, const Math::Vector3& previousOutward,
		float thickness, float margin, Math::Vector3& outBar, Math::Vector3& outNormal)
	{
		return Test(p, pPrevious, a, b, c, outward, aPrevious, previousOutward, thickness, margin, outBar, outNormal);
	}
}