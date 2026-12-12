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

	/**
	 * @brief A hit from a raycast or shape cast: the collider, where it was hit, and which part of it.
	 *
	 * The base of RaycastResult and ShapecastResult. The fields are a snapshot from the query. The helpers
	 * (GetPointVelocity, GetSurfaceMaterial, GetTriangle) read the world when called, so call them before the
	 * collider is removed or its shape changes: they assert and return a default value otherwise.
	 * @ingroup Queries
	 */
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
		float distance = 0.0f;									///< How far along the ray or path the hit is, from its origin.
		Math::Vector3 worldPosition = Math::Vector3::Zero();	///< The hit point on the collider's surface, in world space.
		Math::Vector3 worldNormal = Math::Vector3::Zero();		///< The surface normal at the hit, pointing out of the collider, in world space.

		/** @brief Gets which kind of part was hit: the whole convex shape, a triangle, or a softbody particle or segment. */
		ShapeFeature GetFeature() const
		{
			return feature;
		}

		/** @brief Gets the collider that was hit. */
		ColliderHandle GetCollider() const
		{
			return collider;
		}

		/** @brief Gets what the hit collider is attached to: a rigidbody, a softbody, or nothing for a static collider. */
		OwnerType GetColliderOwnerType() const
		{
			return owner.GetOwnerType();
		}

		/** @brief Gets the shape of the collider that was hit. */
		ShapeHandle GetShape() const
		{
			return shape;
		}

		/** @brief Gets the rigidbody the hit collider is attached to, or an invalid handle if it isn't attached to one. */
		RigidbodyHandle GetRigidbody() const
		{
			return owner.GetOwnerType() == OwnerType::Rigidbody ? RigidbodyHandle(owner.GetOwnerHandle()) : RigidbodyHandle();
		}

		/** @brief Gets the softbody the hit collider is attached to, or an invalid handle if it isn't attached to one. */
		SoftbodyHandle GetSoftbody() const
		{
			return owner.GetOwnerType() == OwnerType::Softbody ? SoftbodyHandle(owner.GetOwnerHandle()) : SoftbodyHandle();
		}

		/**
		 * @brief Gets the index of the triangle that was hit, in its shape.
		 * @return The index, or -1 if the hit isn't on a triangle mesh, height field or softbody triangles shape.
		 * @pre GetFeature is ShapeFeature::Triangle or ShapeFeature::SoftTriangle.
		 */
		int GetTriangleIndex() const
		{
			const bool valid = feature == ShapeFeature::Triangle || feature == ShapeFeature::SoftTriangle;
			QT_ASSERT(valid, "The hit isn't on a triangle");
			return valid ? index : -1;
		}

		/**
		 * @brief Gets the index of the particle that was hit, in its shape.
		 *
		 * Convert it to the softbody's particle index with the shape ref's ToSoftbodyParticleIndex.
		 *
		 * @return The index, or -1 if the hit isn't on a softbody particles shape.
		 * @pre GetFeature is ShapeFeature::SoftParticle.
		 */
		int GetShapeParticleIndex() const
		{
			QT_ASSERT(feature == ShapeFeature::SoftParticle, "The hit isn't on a particle");
			return feature == ShapeFeature::SoftParticle ? index : -1;
		}

		/**
		 * @brief Gets the index of the segment that was hit, in its shape.
		 * @return The index, or -1 if the hit isn't on a softbody segments shape.
		 * @pre GetFeature is ShapeFeature::SoftSegment.
		 */
		int GetSegmentIndex() const
		{
			QT_ASSERT(feature == ShapeFeature::SoftSegment, "The hit isn't on a segment");
			return feature == ShapeFeature::SoftSegment ? index : -1;
		}

		/**
		 * @brief Gets the weights of the hit element's corners at the hit point.
		 * @return Three weights for triangles, `(1 - t, t, 0)` for segments and `(1, 0, 0)` for particles.
		 *         Zero for convex shape hits.
		 * @pre The hit is on a triangle, segment or particle.
		 */
		Math::Vector3 GetBarycentric() const
		{
			if (feature == ShapeFeature::SoftParticle)
				return Math::Vector3(1.0f, 0.0f, 0.0f);

			const bool valid = feature == ShapeFeature::Triangle || feature == ShapeFeature::SoftTriangle || feature == ShapeFeature::SoftSegment;
			QT_ASSERT(valid, "The hit has no corner weights");
			return valid ? barycentric : Math::Vector3::Zero();
		}

		/** @brief Gets the kind of part a query hits on a shape type. Convex shapes are hit as a whole. */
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

		/** @brief Gets the current velocity of the hit point, moving with the hit body, in world space. Zero for static colliders. */
		Math::Vector3 GetPointVelocity() const;

		/** @brief Gets the hit collider's surface material. */
		SurfaceMaterialHandle GetSurfaceMaterial() const;

		/**
		 * @brief Gets the current corners of the triangle that was hit, in world space.
		 * @param[out] outA The first corner.
		 * @param[out] outB The second corner.
		 * @param[out] outC The third corner.
		 * @return `true` if the hit is on a triangle, `false` otherwise.
		 */
		bool GetTriangle(Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC) const;
	};
}