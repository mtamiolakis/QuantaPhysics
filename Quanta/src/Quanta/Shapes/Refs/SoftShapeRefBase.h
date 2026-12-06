#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyView.h>

#include <cstdint>

namespace Quanta
{
	struct DynamicShapeCore;

	// The shape's elements are built when its collider is added, and again when the body's topology changes or they're edited.
	// Before that the counts are 0. Adding or removing elements renumbers them: indices from before point at other elements.
	// Edits take effect at once and update the collider: its bounds, and wake its body.
	class QUANTA_API SoftShapeRefBase : public ShapeRefBase
	{
	public:
		SoftbodyHandle GetBody() const;

		// Particles: their radius. Segments: the tube's. Triangles: the skin's. Positive, in metres.
		float GetRadius() const;
		void SetRadius(float radius) const;
		bool HasSelfCollision() const;

		// The body particles the shape uses.
		uint32_t GetParticleCount() const;
		uint32_t GetParticle(uint32_t index) const;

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