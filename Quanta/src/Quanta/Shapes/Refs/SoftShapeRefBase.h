#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>
#include <Quanta/Collections/Span.h>

#include <cstdint>

namespace Quanta
{
	struct DynamicShapeCore;

	/**
	 * @brief The base of the softbody shape refs, with what the particles, segments and triangles shapes share.
	 *
	 * The shape's elements are built when its collider is added, so until then the counts are 0.
	 * Adding or removing elements renumbers them, so indices from before point at other elements.
	 *
	 * The shape numbers its own particles, from 0 to GetParticleCount() - 1. Getters use these shape particle indices,
	 * while the `Add...` functions take softbody particle indices. Convert with ToSoftbodyParticleIndex and FromSoftbodyParticleIndex.
	 * @ingroup Shapes
	 */
	class QUANTA_API SoftShapeRefBase : public ShapeRefBase
	{
	public:
		/** @brief Gets the softbody whose particles the shape uses. */
		SoftbodyHandle GetSoftbody() const;

		/** @brief Gets the contact radius: the particles' spheres, the segments' tube or the triangles' skin. */
		float GetRadius() const;

		/**
		 * @brief Sets the contact radius.
		 * @param radius The radius. Must be positive.
		 */
		void SetRadius(float radius) const;

		/** @brief Returns `true` if the shape's elements collide with each other, `false` otherwise. */
		bool HasSelfCollision() const;

		/** @brief Gets the number of particles the shape uses. */
		int GetParticleCount() const;

		/**
		 * @brief Converts a shape particle index to the softbody's particle index.
		 * @param shapeParticleIndex The shape particle index.
		 * @return The softbody particle index, or -1 if the ref isn't valid.
		 * @pre The index is in `[0, GetParticleCount())`.
		 */
		int ToSoftbodyParticleIndex(int shapeParticleIndex) const;

		/**
		 * @brief Converts a softbody particle index to the shape's particle index.
		 * @param softbodyParticleIndex The softbody particle index.
		 * @return The shape particle index, or -1 if the shape doesn't use the particle.
		 */
		int FromSoftbodyParticleIndex(int softbodyParticleIndex) const;

		/**
		 * @brief Gets a particle's current position, in world space.
		 * @param shapeParticleIndex The shape particle index.
		 * @return The position, or zero if the ref or its body isn't valid.
		 * @pre The index is in `[0, GetParticleCount())`.
		 */
		Math::Vector3 GetParticlePosition(int shapeParticleIndex) const;

		/**
		 * @brief Gets the particles' positions at the end of the last step, in world space, by shape particle index.
		 *
		 * Empty until the collider is added. Valid until the next step, or until the shape is edited.
		 */
		Collections::Span<Math::Vector3> GetParticlePositions() const;

	protected:
		SoftShapeRefBase() = default;
		SoftShapeRefBase(ShapeHandle handle, PhysicsWorld* physicsWorld) : ShapeRefBase(handle, physicsWorld) {}

		// nullptr when the ref isn't valid.
		virtual const DynamicShapeCore* GetCore() const = 0;

		// Is the ref editable and its body still in the world?
		bool CanEdit() const;

		SoftbodyView GetBodyView() const;
	};
}