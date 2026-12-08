#pragma once

#include <QUANTA_API.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Collisions/ShapeFeature.h>

#include <cstdint>

namespace Quanta
{
	class PhysicsWorld;

	// Common base for RaycastResult and ShapecastResult
	struct QUANTA_API QueryResult
	{
		friend class PhysicsWorld;

	private:
		const PhysicsWorld* world = nullptr;
		ShapeFeature feature = ShapeFeature::Convex;
		int index = -1;                                 // The triangle, shape particle or segment hit, in the shape
		Math::Vector3 barycentric = Math::Vector3::Zero();   // barycentric weights for the hit element

		// Asserts, and returns false, if the collider has changed since this query happened.
		bool IsColliderUnchanged() const;

		// The hit's softbody particles: 1 for particles, 2 for segments, 3 for triangles.
		// Asserts, and returns 0, for other hits.
		int GetSoftbodyParticles(int outParticles[3]) const;

	protected:
		ColliderHandle collider;
		OwnerHandle owner;								// The collider owner
		ShapeHandle shape;                              // The collider shape

	public:
		float distance = 0.0f;                          // Along the ray or path, from its origin
		Math::Vector3 worldPosition = Math::Vector3::Zero();
		Math::Vector3 worldNormal = Math::Vector3::Zero();

		// Gets the part of a collider that was hit.
		ShapeFeature GetFeature() const
		{
			return feature;
		}

		// The collider that was hit.
		ColliderHandle GetCollider() const
		{
			return collider;
		}

		// Gets the type of the body the hit collider belongs to.
		OwnerType GetColliderOwnerType() const
		{
			return owner.GetOwnerType();
		}

		// Gets the shape of the collider that was hit.
		ShapeHandle GetShape() const
		{
			return shape;
		}

		// The rigidbody the collider that was hit belongs to.
		// Returns an invalid handle if the collider that was hit does not belong to a rigidbody.
		RigidbodyHandle GetRigidbody() const
		{
			return owner.GetOwnerType() == OwnerType::Rigidbody ? RigidbodyHandle(owner.GetOwnerHandle()) : RigidbodyHandle();
		}

		// The softbody the collider that was hit belongs to
		// Returns an invalid handle if the collider that was hit does not belong to a softbody.
		SoftbodyHandle GetSoftbody() const
		{
			return owner.GetOwnerType() == OwnerType::Softbody ? SoftbodyHandle(owner.GetOwnerHandle()) : SoftbodyHandle();
		}

		// Mesh, height field and softbody triangle hits. 
		// Asserts, and returns -1, otherwise.
		int GetTriangleIndex() const
		{
			const bool valid = feature == ShapeFeature::Triangle || feature == ShapeFeature::SoftTriangle;
			QT_ASSERT(valid, "The hit isn't on a triangle");
			return valid ? index : -1;
		}

		// Softbody particle hits: the particle's index in the shape (see the shape ref's ToSoftbodyParticleIndex).
		// Asserts, and returns -1, otherwise.
		int GetShapeParticleIndex() const
		{
			QT_ASSERT(feature == ShapeFeature::SoftParticle, "The hit isn't on a particle");
			return feature == ShapeFeature::SoftParticle ? index : -1;
		}

		// Softbody segment hits.
		// Asserts, and returns -1, otherwise.
		int GetSegmentIndex() const
		{
			QT_ASSERT(feature == ShapeFeature::SoftSegment, "The hit isn't on a segment");
			return feature == ShapeFeature::SoftSegment ? index : -1;
		}

		// The corner weights at the hit point: three for triangles, (1 - t, t, 0) for segments, (1, 0, 0) for particles.
		// Asserts, and returns zero, for shape hits.
		Math::Vector3 GetBarycentric() const
		{
			if (feature == ShapeFeature::SoftParticle)
				return Math::Vector3(1.0f, 0.0f, 0.0f);

			const bool valid = feature == ShapeFeature::Triangle || feature == ShapeFeature::SoftTriangle || feature == ShapeFeature::SoftSegment;
			QT_ASSERT(valid, "The hit has no corner weights");
			return valid ? barycentric : Math::Vector3::Zero();
		}

		// The hit kind for a shape type: convex shapes have no element.
		static ShapeFeature FeatureOf(ShapeType type)
		{
			switch (type)
			{
			case ShapeType::TriangleMesh:
			case ShapeType::HeightField:        return ShapeFeature::Triangle;
			case ShapeType::SoftbodyParticles:  return ShapeFeature::SoftParticle;
			case ShapeType::SoftbodySegments:   return ShapeFeature::SoftSegment;
			case ShapeType::SoftbodyTriangles:  return ShapeFeature::SoftTriangle;
			default:                            return ShapeFeature::Convex;
			}
		}

		// --- Helpers, computed on request, when needed ---

		// The velocity of the hit point.
		Math::Vector3 GetPointVelocity() const;

		// The surface material of the hit collider.
		SurfaceMaterialHandle GetSurfaceMaterial() const;

		// The hit triangle's corners, in world space (for TriangleMesh, HeightField and SoftbodyTriangles shapes).
		// Asserts, and returns false, for hits that are not on triangles.
		bool GetTriangle(Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC) const;
	};
}