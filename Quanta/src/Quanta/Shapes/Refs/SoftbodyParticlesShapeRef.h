#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	// Its elements are body particles: GetParticleCount / GetParticle.
	// The first edit turns the default (all particles) into a list: particles the body gains later aren't added.
	class QUANTA_API SoftbodyParticlesShapeRef : public SoftShapeRefBase
	{
	public:
		SoftbodyParticlesShapeRef() = default;
		SoftbodyParticlesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		// Adds body particles, skipping the ones already in the shape. Returns how many were added.
		bool AddParticle(uint32_t particle) const;
		uint32_t AddParticles(Collections::Span<uint32_t> particles) const;

		// Removes body particles. Never removes the last one: remove the collider instead. Returns how many were removed.
		bool RemoveParticle(uint32_t particle) const;
		uint32_t RemoveParticles(Collections::Span<uint32_t> particles) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
