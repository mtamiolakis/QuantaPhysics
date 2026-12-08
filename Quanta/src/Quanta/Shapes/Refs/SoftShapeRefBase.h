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

	// The shape's elements are built when its collider is added, and again when the body's topology changes or they're edited.
	// Before that the counts are 0. Adding or removing elements renumbers them: indices from before point at other elements.
	// Edits take effect at once and update the collider: its bounds, and wake its body.
	// Reads use the shape's own particle indices (0 .. GetParticleCount() - 1). Adds take softbody particle indices.
	// Convert between the two with ToSoftbodyParticleIndex / FromSoftbodyParticleIndex.
	class QUANTA_API SoftShapeRefBase : public ShapeRefBase
	{
	public:
		SoftbodyHandle GetBody() const;

		// Particles: their radius. Segments: the tube's. Triangles: the skin's. Positive, in metres.
		float GetRadius() const;
		void SetRadius(float radius) const;
		bool HasSelfCollision() const;

		// The number of particles the shape uses.
		uint32_t GetParticleCount() const;

		// The softbody particle index of a shape particle. UINT32_MAX if the ref isn't valid.
		uint32_t ToSoftbodyParticleIndex(uint32_t shapeParticleIndex) const;

		// The shape particle index of a softbody particle. UINT32_MAX if the shape doesn't use it. Linear in GetParticleCount().
		uint32_t FromSoftbodyParticleIndex(uint32_t softbodyParticleIndex) const;

		// The current world position of a shape particle. Zero if the ref or its body isn't valid.
		Math::Vector3 GetParticlePosition(uint32_t shapeParticleIndex) const;

		// The world positions of the shape's particles, indexed by shape particle index, as of the end of the last step.
		// Empty until the collider is added. Valid until the next step, or until the shape is edited or its body's topology changes.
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