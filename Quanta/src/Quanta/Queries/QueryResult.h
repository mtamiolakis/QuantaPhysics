#pragma once

#include <cstdint>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	class PhysicsWorld;

	// The part of a collider a query hit.
	enum class HitFeature : uint8_t
	{
		Shape,          // A convex shape, with no element
		Triangle,       // A triangle of a mesh or height field
		SoftParticle,   // A particle of a softbody
		SoftSegment,    // A segment between two particles of a softbody
		SoftTriangle,   // A triangle between three particles of a softbody
	};

	// Common base for RaycastResult and ShapecastResult
	struct QueryResult
	{
		friend class PhysicsWorld;

	private:
		const PhysicsWorld* world = nullptr;
		HitFeature feature = HitFeature::Shape;
		int index = -1;                                 // The triangle, particle or segment hit
		Math::Vector3 barycentric = Math::Vector3::Zero();   // barycentric weights for the hit element

	protected:
		ColliderHandle collider;
		OwnerHandle owner;								// The collider owner
		ShapeHandle shape;                              // The collider shape

	public:
		float distance = 0.0f;                          // Along the ray or path, from its origin
		Math::Vector3 worldPosition = Math::Vector3::Zero();
		Math::Vector3 worldNormal = Math::Vector3::Zero();

		// Gets the part of a collider that was hit.
		HitFeature GetFeature() const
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
			const bool valid = feature == HitFeature::Triangle || feature == HitFeature::SoftTriangle;
			QT_ASSERT(valid, "The hit isn't on a triangle");
			return valid ? index : -1;
		}

		// Softbody particle hits.
		// Asserts, and returns -1, otherwise.
		int GetParticleIndex() const
		{
			QT_ASSERT(feature == HitFeature::SoftParticle, "The hit isn't on a particle");
			return feature == HitFeature::SoftParticle ? index : -1;
		}

		// Softbody segment hits.
		// Asserts, and returns -1, otherwise.
		int GetSegmentIndex() const
		{
			QT_ASSERT(feature == HitFeature::SoftSegment, "The hit isn't on a segment");
			return feature == HitFeature::SoftSegment ? index : -1;
		}

		// The corner weights at the hit point: three for triangles, (1 - t, t, 0) for segments.
		// Asserts, and returns zero, for shape and particle hits.
		Math::Vector3 GetBarycentric() const
		{
			const bool valid = feature == HitFeature::Triangle || feature == HitFeature::SoftTriangle || feature == HitFeature::SoftSegment;
			QT_ASSERT(valid, "The hit has no corner weights");
			return valid ? barycentric : Math::Vector3::Zero();
		}

		// The hit kind for a shape type: convex shapes have no element.
		static HitFeature FeatureOf(ShapeType type)
		{
			switch (type)
			{
			case ShapeType::TriangleMesh:
			case ShapeType::HeightField:        return HitFeature::Triangle;
			case ShapeType::SoftbodyParticles:  return HitFeature::SoftParticle;
			case ShapeType::SoftbodySegments:   return HitFeature::SoftSegment;
			case ShapeType::SoftbodyTriangles:  return HitFeature::SoftTriangle;
			default:                            return HitFeature::Shape;
			}
		}
	};
}